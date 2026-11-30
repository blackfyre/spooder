//go:build !linux

package recorder

import "errors"

// freeBytes is not known off Linux: the recorder logs without the check.
func freeBytes(string) (uint64, error) { return 0, errors.ErrUnsupported }
