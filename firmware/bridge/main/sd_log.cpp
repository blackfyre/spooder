#include "sd_log.h"

#include <Arduino.h>
#include <driver/sdmmc_host.h>
#include <esp_heap_caps.h>
#include <esp_vfs_fat.h>
#include <sdmmc_cmd.h>
#include <stdio.h>
#include <stdlib.h>
#include <atomic>
#include "diskio_sdmmc.h"
#include "ff.h"
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "identity/build_identity.h"
#include "link.h"
#include "session_log/producer.h"
#if SD_CARD_DETECT
#include "board_i2c.h"
#endif

namespace sd_log
{

using namespace session_log;

// The TF slot on the Waveshare ESP32-S3-Touch-LCD-3.5 (Rev 2.0 schematic,
// as Waveshare's examples use it): a 1-bit SD bus through the GPIO matrix,
// with the board's 10 kOhm pull-ups. The slot's D3 is not on a GPIO, so
// there is no SPI mode. GPIO9/10/11 also reach header J8 and stay
// unconnected there.
constexpr gpio_num_t CLK_PIN = GPIO_NUM_11;
constexpr gpio_num_t CMD_PIN = GPIO_NUM_10;
constexpr gpio_num_t D0_PIN = GPIO_NUM_9;
static_assert(CLK_PIN != robot_link::TX_PIN && CLK_PIN != robot_link::RX_PIN && CMD_PIN != robot_link::TX_PIN &&
                  CMD_PIN != robot_link::RX_PIN && D0_PIN != robot_link::TX_PIN && D0_PIN != robot_link::RX_PIN,
              "the TF slot's pins must not take the robot link's UART pins");

// Every SDMMC command's timeout, the data transfers' included (the driver's
// defaults are 1 s for commands and 5 s for writes). A pulled card fails a
// write within about three of these (the write, its status and the written
// block count), and the writer's one status check after it takes one more,
// so with the 1 s write interval a removal is noticed within the spec's 5 s.
// Long enough for an SDXC card's 500 ms write busy time between blocks.
constexpr int COMMAND_TIMEOUT_MS = 1000;

// Where esp_vfs_fat_sdmmc_mount registers the volume; the log uses FatFS's
// own calls on its drive, so a short write (no space) and an error differ.
static const char BASE_PATH[] = "/sdlog";
static const char FOLDER[] = "Spooder";
static const char LOGS_FOLDER[] = "Spooder/logs";

// The message buffer between the link task and the writer task: about 4.6 s
// of records at the design's rate (D6), so a 1 s card stall drops nothing.
constexpr size_t MESSAGE_BUFFER_BYTES = 32 * 1024;
// The link task's send never waits: a full buffer refuses the record, which
// the producer counts as dropped.
constexpr TickType_t SEND_TIMEOUT_TICKS = 0;
static_assert(SEND_TIMEOUT_TICKS == 0, "the link task must never wait on the log's message buffer");

// The writer task: below every other task (the link 5, UDP 2), on the core
// the link task does not run on.
constexpr UBaseType_t WRITER_PRIORITY = 1;
constexpr BaseType_t WRITER_CORE = ARDUINO_RUNNING_CORE == 0 ? 1 : 0;
constexpr uint32_t WRITER_STACK = 6144;
// How long the writer waits for a message before it runs its timers.
constexpr uint32_t RECEIVE_WAIT_MS = 50;
// The longest a restart waits for the file to end. A working card needs a
// block write and a sync; after a stall the drain may write up to eight 4 KiB
// blocks (the 32 KiB buffer) first, which a slow card may not finish in
// time: the restart then cuts the file off as a power cut would (design).
constexpr uint32_t STOP_TIMEOUT_MS = 1500;
#if SD_CARD_DETECT
constexpr uint32_t CARD_DETECT_PERIOD_MS = 250;
constexpr uint32_t CARD_DETECT_LOCK_TIMEOUT_MS = 20;
// The CD contact closes to ground with a card in (R62 pulls it up when the
// slot is empty): assumed until task 6.1 confirms the polarity on a board.
constexpr bool CARD_DETECT_ACTIVE_LOW = true;
#endif
#if SD_LOG_STALL_MS > 0
constexpr uint32_t STALL_EVERY_MS = 60000;
constexpr uint32_t STALL_SLICE_MS = 50;
#endif

static_assert(BOUNDARY_SIZE <= MAX_BRIDGE_RECORD_SIZE, "the writer's receive buffer holds every message");

// Shared between the link task, the writer task and the screen, guarded by
// lock (held only to copy these).
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Publication publication; // the writer's, for the producer
static DropCounts drops;        // the producer's, for the view
static View shownView = {State::NoCard, 0, 0, 0};

static MessageBufferHandle_t buffer; // set once by start()
static StaticMessageBuffer_t bufferControl;

// stop()'s request to the writer task, and the task's answer.
static std::atomic<bool> stopRequested{false};
static SemaphoreHandle_t stopped; // set once by start()
static StaticSemaphore_t stoppedControl;

static void publishView();

// --- the producer's side (the link task) ---------------------------------------

struct BufferSink final : Sink
{
  bool send(const uint8_t *message, int length) override
  {
    if (buffer == nullptr || length <= 0)
      return false;
    return xMessageBufferSend(buffer, message, (size_t)length, SEND_TIMEOUT_TICKS) == (size_t)length;
  }
};

struct PublicationGate final : Gate
{
  Publication read() override
  {
    portENTER_CRITICAL(&lock);
    Publication p = publication;
    portEXIT_CRITICAL(&lock);
    return p;
  }
};

static BufferSink sink;
static PublicationGate gate;
static Producer producer(sink, gate);
static CountSampler sampler;

static void publishDrops()
{
  DropCounts d = producer.dropCounts();
  portENTER_CRITICAL(&lock);
  drops = d;
  portEXIT_CRITICAL(&lock);
}

void offerSent(const uint8_t *frame, int length, uint32_t nowMs)
{
  producer.offerFrame(KIND_SENT_FRAME, frame, length, nowMs);
  publishDrops();
}

void offerReceived(const uint8_t *frame, int length, uint32_t nowMs)
{
  producer.offerFrame(KIND_ROBOT_FRAME, frame, length, nowMs);
  publishDrops();
}

void offerCounts(uint32_t accepted, uint32_t rejected, uint32_t nowMs)
{
  sampler.offer(producer, accepted, rejected, nowMs);
  publishDrops();
}

// --- the writer's side (the writer task) ---------------------------------------

#if SD_LOG_STALL_MS > 0
static uint32_t recordingSinceMs;
static uint32_t stallsDone;
#endif

struct BufferPublisher final : Publisher
{
  void publishOpen(uint32_t fileId, uint32_t startMs) override
  {
    // The writer task is the buffer's only reader: discard what an earlier
    // file left queued, so none of it lands in this one.
    static uint8_t discard[MAX_BRIDGE_RECORD_SIZE];
    while (xMessageBufferReceive(buffer, discard, sizeof(discard), 0) > 0)
    {
    }
#if SD_LOG_STALL_MS > 0
    recordingSinceMs = millis();
    stallsDone = 0;
#endif
    portENTER_CRITICAL(&lock);
    publication.open = true;
    publication.fileId = fileId;
    publication.startMs = startMs;
    portEXIT_CRITICAL(&lock);
  }

  void publishClosed() override
  {
    portENTER_CRITICAL(&lock);
    publication.open = false;
    portEXIT_CRITICAL(&lock);
  }

  void requestRoll() override
  {
    portENTER_CRITICAL(&lock);
    publication.rollCount++;
    portEXIT_CRITICAL(&lock);
  }
};

static sdmmc_host_t hostConfig()
{
  sdmmc_host_t host = SDMMC_HOST_DEFAULT();
  // 1-bit only; DEINIT_ARG tells the driver deinit_p takes the slot.
  host.flags = SDMMC_HOST_FLAG_1BIT | SDMMC_HOST_FLAG_DEINIT_ARG;
  host.command_timeout_ms = COMMAND_TIMEOUT_MS;
  return host;
}

static sdmmc_slot_config_t slotConfig()
{
  sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
  // The defaults put D1 to D7 on pins the board uses for other things (the
  // link's GPIO17/18 among them): name only the 1-bit bus.
  slot.clk = CLK_PIN;
  slot.cmd = CMD_PIN;
  slot.d0 = D0_PIN;
  slot.d1 = GPIO_NUM_NC;
  slot.d2 = GPIO_NUM_NC;
  slot.d3 = GPIO_NUM_NC;
  slot.d4 = GPIO_NUM_NC;
  slot.d5 = GPIO_NUM_NC;
  slot.d6 = GPIO_NUM_NC;
  slot.d7 = GPIO_NUM_NC;
  slot.cd = SDMMC_SLOT_NO_CD;
  slot.wp = SDMMC_SLOT_NO_WP;
  slot.width = 1;
  slot.flags = 0;
  return slot;
}

// The card through ESP-IDF's SDMMC driver and FatFS. It never formats,
// renames, deletes or overwrites anything.
class SdCard final : public Card
{
public:
  MountResult mount() override
  {
    esp_vfs_fat_mount_config_t config = {};
    config.format_if_mount_failed = false; // the bridge never formats a card
    config.max_files = 1;
    config.allocation_unit_size = 0;
    config.disk_status_check_enable = false;
    sdmmc_host_t host = hostConfig();
    sdmmc_slot_config_t slot = slotConfig();
    // f_mount only: no free-space count, which can scan a large FAT for
    // seconds (a full card is found by the short write).
    esp_err_t e = esp_vfs_fat_sdmmc_mount(BASE_PATH, &host, &slot, &config, &card_);
    if (e == ESP_OK)
    {
      BYTE pdrv = ff_diskio_get_pdrv_card(card_);
      snprintf(drive_, sizeof(drive_), "%u:", (unsigned)pdrv);
      last_ = *card_;
      haveLast_ = true;
      uint64_t bytes = (uint64_t)card_->csd.capacity * (uint64_t)card_->csd.sector_size;
      printf("SD log: card mounted, %lu MB\n", (unsigned long)(bytes / (1024u * 1024u)));
      return MountResult::Mounted;
    }
    card_ = nullptr;
    haveLast_ = false;
    // The card answered but f_mount failed: no FAT16/FAT32 volume (exFAT,
    // unformatted or damaged).
    if (e == ESP_FAIL)
    {
      printf("SD log: card holds no FAT16/FAT32 volume\n");
      return MountResult::Unusable;
    }
    return MountResult::NoCard;
  }

  void unmount() override
  {
    if (card_ == nullptr)
      return;
    last_ = *card_; // for answers(): the card's address stays known
    haveLast_ = true;
    esp_vfs_fat_sdcard_unmount(BASE_PATH, card_); // frees card_ and stops the host
    card_ = nullptr;
  }

  // One status command to the card last initialised (the host is started
  // just for it), or a whole initialisation when none is known. A card
  // removed, or removed and inserted again, does not answer the status.
  bool answers() override
  {
    // Only called unmounted (after unmount(), or in a state with no card
    // mounted), so the host is started just for it.
    sdmmc_host_t host = hostConfig();
    sdmmc_slot_config_t slot = slotConfig();
    if (sdmmc_host_init() != ESP_OK)
      return false;
    if (sdmmc_host_init_slot(host.slot, &slot) != ESP_OK)
    {
      sdmmc_host_deinit();
      haveLast_ = false;
      return false;
    }
    bool ok;
    if (haveLast_)
      ok = sdmmc_get_status(&last_) == ESP_OK;
    else
    {
      sdmmc_card_t c = {};
      ok = sdmmc_card_init(&host, &c) == ESP_OK;
      if (ok)
        last_ = c;
    }
    sdmmc_host_deinit_slot(host.slot); // the host too, with no other slot started
    haveLast_ = ok;
    return ok;
  }

  IoResult makeFolder() override
  {
    char path[32];
    snprintf(path, sizeof(path), "%s/%s", drive_, FOLDER);
    IoResult r = folderResult(f_mkdir(path));
    if (r != IoResult::Ok)
      return r;
    snprintf(path, sizeof(path), "%s/%s", drive_, LOGS_FOLDER);
    return folderResult(f_mkdir(path));
  }

  IoResult list(NameScan &scan) override
  {
    char path[32];
    snprintf(path, sizeof(path), "%s/%s", drive_, LOGS_FOLDER);
    FF_DIR dir;
    if (f_opendir(&dir, path) != FR_OK)
      return IoResult::Failed;
    FILINFO info;
    IoResult r = IoResult::Ok;
    for (;;)
    {
      FRESULT f = f_readdir(&dir, &info);
      if (f != FR_OK)
      {
        r = IoResult::Failed;
        break;
      }
      if (info.fname[0] == '\0')
        break; // the end of the folder
      scan.add(info.fname);
    }
    f_closedir(&dir);
    return r;
  }

  IoResult createNew(const char *name) override
  {
    char path[48];
    snprintf(path, sizeof(path), "%s/%s/%s", drive_, LOGS_FOLDER, name);
    FRESULT f = f_open(&file_, path, FA_WRITE | FA_CREATE_NEW); // never an existing file
    if (f == FR_OK)
    {
      fileOpen_ = true;
      printf("SD log: recording %s/%s\n", LOGS_FOLDER, name);
      return IoResult::Ok;
    }
    return f == FR_DENIED ? IoResult::NoSpace : IoResult::Failed;
  }

  IoResult write(const uint8_t *data, int length) override
  {
    if (!fileOpen_)
      return IoResult::Failed;
#if SD_LOG_STALL_MS > 0
    stallIfDue();
#endif
    UINT written = 0;
    if (f_write(&file_, data, (UINT)length, &written) != FR_OK)
      return IoResult::Failed;
    return written < (UINT)length ? IoResult::NoSpace : IoResult::Ok;
  }

  IoResult sync() override
  {
    if (!fileOpen_)
      return IoResult::Failed;
    return f_sync(&file_) == FR_OK ? IoResult::Ok : IoResult::Failed;
  }

  void close() override
  {
    if (!fileOpen_)
      return;
    f_close(&file_); // a failure leaves nothing more to do
    fileOpen_ = false;
  }

private:
  // FR_DENIED: no free cluster or directory entry.
  static IoResult folderResult(FRESULT f)
  {
    if (f == FR_OK || f == FR_EXIST)
      return IoResult::Ok;
    return f == FR_DENIED ? IoResult::NoSpace : IoResult::Failed;
  }

#if SD_LOG_STALL_MS > 0
  // Test only (design D2b): hold the card path once per whole minute of
  // recording, before the staged block is written, refreshing the view so
  // the screen shows drops while the buffer fills.
  static void stallIfDue()
  {
    uint32_t minutes = (millis() - recordingSinceMs) / STALL_EVERY_MS;
    if (minutes <= stallsDone)
      return;
    stallsDone = minutes;
    printf("SD log: test stall %u ms\n", (unsigned)SD_LOG_STALL_MS);
    for (uint32_t slept = 0; slept < SD_LOG_STALL_MS; slept += STALL_SLICE_MS)
    {
      vTaskDelay(pdMS_TO_TICKS(STALL_SLICE_MS));
      publishView();
    }
  }
#endif

  sdmmc_card_t *card_ = nullptr; // while mounted
  sdmmc_card_t last_ = {};       // the card last initialised
  bool haveLast_ = false;
  char drive_[8] = "0:"; // "N:", N the FatFS drive number
  FIL file_ = {};
  bool fileOpen_ = false;
};

static SdCard card;
static BufferPublisher publisher;
static Writer *writer; // set once by start()

static void publishView()
{
  portENTER_CRITICAL(&lock);
  DropCounts d = drops;
  portEXIT_CRITICAL(&lock);
  View v = writer->view(d);
  portENTER_CRITICAL(&lock);
  shownView = v;
  portEXIT_CRITICAL(&lock);
}

static const char *stateText(State s)
{
  switch (s)
  {
  case State::NoCard:
    return "no card";
  case State::Recording:
    return "recording";
  case State::Full:
    return "card full";
  case State::CardError:
    return "card error";
  case State::NamesUsedUp:
    return "names used up";
  }
  abort(); // unreachable: every state is named above
}

#if SD_CARD_DETECT
static CardDetect readCardDetect()
{
  uint8_t levels = 0;
  // The adapter's one read for the log; any error (the lock's timeout, the
  // bus, a bring-up that failed) is unknown, and the writer probes.
  if (board_i2c::expanderReadInputs(levels, CARD_DETECT_LOCK_TIMEOUT_MS) != ESP_OK)
    return CardDetect::Unknown;
  bool low = (levels & board_i2c::EXIO_SD_DETECT) == 0;
  return low == CARD_DETECT_ACTIVE_LOW ? CardDetect::Present : CardDetect::Absent;
}
#endif

static void writerTask(void *)
{
  static uint8_t message[MAX_BRIDGE_RECORD_SIZE];
  CardDetect detect = CardDetect::Unknown;
#if SD_CARD_DETECT
  bool detectRead = false;
  uint32_t detectAtMs = 0;
#endif
  State shownState = State::NoCard;
  for (;;)
  {
    if (stopRequested.load())
    {
      // A restart follows: close the producer's gate (no more records are
      // encoded), take what is queued, end the file and stop.
      publisher.publishClosed();
      size_t queued;
      while ((queued = xMessageBufferReceive(buffer, message, sizeof(message), 0)) > 0)
        writer->take(message, (int)queued, millis());
      writer->finish(millis());
      publishView();
      printf("SD log: stopped for a restart\n");
      xSemaphoreGive(stopped);
      vTaskSuspend(nullptr);
    }
    size_t n = xMessageBufferReceive(buffer, message, sizeof(message), pdMS_TO_TICKS(RECEIVE_WAIT_MS));
    uint32_t now = millis();
    if (n > 0)
      writer->take(message, (int)n, now);
#if SD_CARD_DETECT
    if (!detectRead || now - detectAtMs >= CARD_DETECT_PERIOD_MS)
    {
      detect = readCardDetect();
      detectRead = true;
      detectAtMs = now;
    }
#endif
    writer->poll(now, detect);
    publishView();
    if (writer->state() != shownState)
    {
      shownState = writer->state();
      printf("SD log: %s\n", stateText(shownState));
    }
  }
}

static BootMode bootModeOf(drive_mode::Mode mode)
{
  switch (mode)
  {
  case drive_mode::Mode::Wifi:
    return BootMode::WifiDrive;
  case drive_mode::Mode::Setup:
    return BootMode::Setup;
  }
  abort(); // unreachable: every mode is named above; no fallback mode
}

void start(drive_mode::Mode mode)
{
  if (writer != nullptr)
    return;
  // Internal RAM: the buffer is touched from both cores at every record, and
  // the staging block is DMA-capable for the SDMMC host.
  auto *storage = (uint8_t *)heap_caps_malloc(MESSAGE_BUFFER_BYTES + 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  auto *staging = (uint8_t *)heap_caps_malloc(STAGING_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
  if (storage == nullptr || staging == nullptr)
  {
    printf("SD log: no memory, not started\n");
    free(storage);
    free(staging);
    return;
  }
  // FreeRTOS wants one byte more storage than the buffer's size.
  buffer = xMessageBufferCreateStatic(MESSAGE_BUFFER_BYTES, storage, &bufferControl);
  stopped = xSemaphoreCreateBinaryStatic(&stoppedControl);
  Config config = {bootModeOf(mode), build_identity::ID, staging};
  writer = new Writer(card, publisher, config);
#if SD_CARD_DETECT
  printf("SD log: card detect on EXIO3\n");
#endif
  if (xTaskCreatePinnedToCore(writerTask, "sd-log", WRITER_STACK, nullptr, WRITER_PRIORITY, nullptr, WRITER_CORE) !=
      pdPASS)
  {
    // No writer: nothing is ever published open, so the producer records
    // nothing; a later start() may try again.
    printf("SD log: no memory for the writer task, not started\n");
    delete writer;
    writer = nullptr;
    vMessageBufferDelete(buffer);
    buffer = nullptr;
    free(storage);
    free(staging);
    return;
  }
}

View view()
{
  portENTER_CRITICAL(&lock);
  View v = shownView;
  portEXIT_CRITICAL(&lock);
  return v;
}

void stop()
{
  if (writer == nullptr)
    return;
  stopRequested.store(true);
  if (xSemaphoreTake(stopped, pdMS_TO_TICKS(STOP_TIMEOUT_MS)) != pdTRUE)
    printf("SD log: the file did not end within %u ms\n", (unsigned)STOP_TIMEOUT_MS);
}

} // namespace sd_log
