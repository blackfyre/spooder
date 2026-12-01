#include "wifi_drive.h"

#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <esp_mac.h>
#include <lwip/sockets.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_power.h"
#include "display.h"
#include "identity/build_identity.h"
#include "link.h"
#include "sd_log.h"
#include "setup/access_point.h"
#include "setup/setup_entry.h"
#include "setup_mode.h"
#include "status/page_button.h"
#include "wifi_drive/drive_mode.h"
#include "wifi_drive/handheld_controller.h"

// --- the boot mode ---------------------------------------------------------------

namespace
{
// The C mirror of drive_mode::Mode for app_main. With no default case, a new
// boot mode fails the build (-Wswitch) until it is mirrored.
constexpr enum bridge_boot_mode toBootMode(drive_mode::Mode m)
{
  switch (m)
  {
  case drive_mode::Mode::Wifi:
    return BRIDGE_BOOT_WIFI;
  case drive_mode::Mode::Setup:
    return BRIDGE_BOOT_SETUP;
  }
  abort(); // unreachable: every mode is named above; no fallback boot mode
}

// Each C value is pinned to its boot mode, by the conversion and by value.
static_assert(toBootMode(drive_mode::Mode::Wifi) == BRIDGE_BOOT_WIFI &&
                  (int)BRIDGE_BOOT_WIFI == (int)drive_mode::Mode::Wifi,
              "BRIDGE_BOOT_WIFI mirrors drive_mode::Mode::Wifi");
static_assert(toBootMode(drive_mode::Mode::Setup) == BRIDGE_BOOT_SETUP &&
                  (int)BRIDGE_BOOT_SETUP == (int)drive_mode::Mode::Setup,
              "BRIDGE_BOOT_SETUP mirrors drive_mode::Mode::Setup");
} // namespace

enum bridge_boot_mode bridge_boot_mode_select(bool setupRequested)
{
  return toBootMode(drive_mode::select(setupRequested));
}

// --- WiFi drive -----------------------------------------------------------------

namespace wifi_drive
{

constexpr int MAX_STATIONS = 1;
constexpr int WIFI_CHANNEL = 1;
static const char PASSWORD_KEY[] = "drive_pass"; // in NVS namespace "spooder"
// The BOOT button (GPIO0, active low, board pull-up): held during the logo
// it restarts into setup mode; afterwards it pages. A strapping pin, so it
// is read only once the bridge runs, never at reset.
constexpr int SETUP_BUTTON_PIN = 0;
constexpr uint32_t TASK_PERIOD_MS = 2;
constexpr uint32_t COUNTS_LOG_MS = 10000; // the outcome counts and the longest command interval on the console
// One byte more than a command frame, so a longer datagram reads as longer
// (lwIP truncates to the buffer) and is discarded.
constexpr int DATAGRAM_BUFFER = protocol::COMMAND_FRAME_SIZE + 1;

static char ssid[access_point::SSID_SIZE];
static char password[access_point::PASSWORD_LENGTH + 1];

static setup_entry::Hold setupHold;
static page_button::State pageButton;

static int sock = -1;
static std::atomic<uint32_t> sendFailures; // relay datagrams lwIP refused

static void openSocket()
{
  sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (sock < 0)
  {
    printf("WiFi drive: no UDP socket\n");
    return;
  }
  sockaddr_in addr = {};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(handheld_controller::PORT);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(sock, (sockaddr *)&addr, sizeof(addr)) != 0)
  {
    printf("WiFi drive: UDP port %u not bound\n", handheld_controller::PORT);
    close(sock);
    sock = -1;
    return;
  }
  // One window: the task gets back to the relay at least that often.
  timeval timeout = {};
  timeout.tv_usec = handheld_controller::WINDOW_MS * 1000;
  setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
}

// Sends every frame waiting for the relay, one per datagram, never waiting.
static void relay()
{
  uint8_t frame[protocol::MAX_FRAME_SIZE];
  handheld_controller::Sender to;
  int n;
  while ((n = robot_link::handheldTakeRelay(frame, to)) > 0)
  {
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(to.port);
    addr.sin_addr.s_addr = to.address;
    if (sendto(sock, frame, n, MSG_DONTWAIT, (sockaddr *)&addr, sizeof(addr)) != n)
      sendFailures++;
  }
}

// Reads the handheld's datagrams, at most a window's budget per window: once
// it is spent the rest stay in lwIP's bounded receive mailbox
// (CONFIG_LWIP_UDP_RECVMBOX_SIZE, smaller than the budget) until the next
// window, so none waits longer than one window.
static void udpTask(void *)
{
  uint8_t datagram[DATAGRAM_BUFFER];
  for (;;)
  {
    relay();
    uint32_t now = millis();
    uint32_t untilNext = robot_link::handheldReadDelayMs(now);
    if (untilNext > 0)
    {
      vTaskDelay(pdMS_TO_TICKS(untilNext) > 0 ? pdMS_TO_TICKS(untilNext) : 1);
      continue;
    }
    sockaddr_in from = {};
    socklen_t fromLen = sizeof(from);
    int n = recvfrom(sock, datagram, sizeof(datagram), 0, (sockaddr *)&from, &fromLen);
    if (n < 0)
      continue; // the timeout: no datagram this window
    handheld_controller::Sender sender = {from.sin_addr.s_addr, ntohs(from.sin_port)};
    robot_link::handheldAccept(datagram, n, sender); // stamped on receipt
  }
}

static void logCounts(uint32_t now)
{
  static uint32_t lastMs;
  static uint32_t shown[handheld_controller::OUTCOME_COUNT + 3];
  if (now - lastMs < COUNTS_LOG_MS)
    return;
  lastMs = now;
  static robot_link::HandheldView view;
  robot_link::handheldView(view);
  uint32_t current[handheld_controller::OUTCOME_COUNT + 3];
  memcpy(current, view.counts, sizeof(view.counts));
  current[handheld_controller::OUTCOME_COUNT] = view.relayDropped;
  current[handheld_controller::OUTCOME_COUNT + 1] = sendFailures.load();
  // Taken every report, so each line covers the 10 s since the last one; a
  // line is printed when it or a count differs from the last line printed.
  current[handheld_controller::OUTCOME_COUNT + 2] = robot_link::takeLongestCommandIntervalMs();
  if (memcmp(current, shown, sizeof(current)) == 0)
    return;
  memcpy(shown, current, sizeof(current));
  using handheld_controller::Outcome;
  printf("WiFi drive: accepted %lu, rate-limited %lu, malformed %lu, other sender %lu, stale %lu, jump %lu; relay "
         "dropped %lu, send failed %lu; longest command interval %lu ms\n",
         (unsigned long)current[(int)Outcome::Accepted], (unsigned long)current[(int)Outcome::RateLimited],
         (unsigned long)current[(int)Outcome::Malformed], (unsigned long)current[(int)Outcome::OtherSender],
         (unsigned long)current[(int)Outcome::Stale], (unsigned long)current[(int)Outcome::Jump],
         (unsigned long)view.relayDropped, (unsigned long)current[handheld_controller::OUTCOME_COUNT + 1],
         (unsigned long)current[handheld_controller::OUTCOME_COUNT + 2]);
}

// The screen and the button.
static void driveTask(void *)
{
  for (;;)
  {
    uint32_t now = millis();
    if (display::showingLogo())
    {
      bool pressed = digitalRead(SETUP_BUTTON_PIN) == LOW;
      if (setup_entry::update(setupHold, pressed, now))
      {
        printf("setup button held: restarting into setup mode\n");
        setup_mode::restartIntoSetup();
      }
      display::holdLogo(setup_entry::held(setupHold));
    }
    else if (display::statusShown())
    {
      page_button::update(pageButton, digitalRead(SETUP_BUTTON_PIN) == LOW, now);
    }

    static robot_link::HandheldView view;
    robot_link::handheldView(view);
    // Its emergency stop is the one the command frames carry.
    robot_link::Status link = robot_link::status(true); // with the takes for the screen

    display::Drive drive = {};
    drive.handheld = view.state;
    drive.network = ssid;
    drive.password = password;
    display::update(now, pageButton.page, view.desired, link, drive);
    logCounts(now);
    vTaskDelay(pdMS_TO_TICKS(TASK_PERIOD_MS));
  }
}

} // namespace wifi_drive

void wifi_drive_start(void)
{
  using namespace wifi_drive;
  char banner[build_identity::BANNER_SIZE];
  build_identity::banner(banner, sizeof(banner), "bridge", build_identity::ID);
  printf("%s", banner);
  initArduino();
  printf("spooder bridge: WiFi drive\n");

  // The board bring-up after the link (the link task never touches I2C, so
  // frames keep flowing whatever the bus does) and before the display (it
  // resets the panel) and WiFi.
  robot_link::start(drive_mode::Mode::Wifi); // command frames from here on
  printf("%s\n", robot_link::PINS_TEXT);
  board_power::start();
  sd_log::start(drive_mode::Mode::Wifi); // after the bring-up: card detect reads the expander

  display::setup(build_identity::ID); // logo first
  pinMode(SETUP_BUTTON_PIN, INPUT_PULLUP);
  display::bootMessage(robot_link::PINS_TEXT);
  board_power::showInStartupLog();

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
  access_point::driveSsid(mac, ssid);
  setup_mode::loadPassword(PASSWORD_KEY, password); // before WiFi starts

  WiFi.persistent(false); // nothing of the WiFi configuration goes to flash
  WiFi.mode(WIFI_AP);
  bool up = WiFi.softAP(ssid, password, WIFI_CHANNEL, 0, MAX_STATIONS);
  if (!up)
    printf("WiFi drive: access point failed to start\n");
  display::bootMessage("WiFi drive");
  char line[32];
  snprintf(line, sizeof(line), "Net %s", ssid);
  display::bootMessage(line, up);
  openSocket();
  display::bootMessage(sock >= 0 ? "Handheld: UDP 52040" : "Handheld: no UDP port", sock >= 0);
  printf("WiFi drive: access point %s, UDP port %u\n", ssid, handheld_controller::PORT);
  display::bootMessage("Ready!");
  display::bootMessage("Waiting on handheld...");

  // Below the link task (priority 5) on its core, so neither the datagrams
  // nor the screen ever delay command frames; the UDP task above the screen,
  // so a slow redraw never delays reading.
  if (sock >= 0)
    xTaskCreatePinnedToCore(udpTask, "udp", 4096, nullptr, 2, nullptr, ARDUINO_RUNNING_CORE);
  xTaskCreatePinnedToCore(driveTask, "wifi-drive", 8192, nullptr, 1, nullptr, ARDUINO_RUNNING_CORE);
}
