# libpinedio-usb

Userspace driver for [PINE64 LoRa USB Adapter](https://pine64.com/product/pinedio-usb-lora-adapter/). Work in progress, do not use yet, API and stuff can change anytime!

# This fork: the poll thread

- One poll thread per opened device, from `pinedio_init` to `pinedio_deinit`. `pinedio_attach_interrupt` /
  `pinedio_deattach_interrupt` only enable or disable a pin. Unlike pine64's library, detaching the last pin does
  not stop or join the thread; it waits idle until `pinedio_deinit`.
- `pinedio_deinit` returns `int32_t`. 0: the thread has terminated, every counted call has made its last access,
  the transfers, handle, mutex and condvar are gone (a second call returns 0). -1: nothing released, call again
  (also while a USB transfer whose callback did not come within the drain deadline is outstanding, or a call or
  a poll callback has not returned, or the poll thread has not ended, within that deadline: deinit never waits
  longer than it).
- A USB request without progress for `PINEDIO_XFER_MS` (3 s) fails with -1 instead of waiting for ever.
- A pin read whose request went out whole and whose answer times out (1 s) with not one byte is asked once more:
  `pinedio_digital_read`, `pinedio_get_irq_state` and the poll thread's. Before that a read of 20 ms takes away an
  answer that comes late; one that comes later still is not caught. The log then says `<function>: asked once more,
  answered`. When that fails too, or a pin read fails in any other way, every later call that needs the device
  returns -1 until `pinedio_deinit` and a new init. SPI transfers and writes are not repeated.
- So a pin read takes about 1 s longer when an answer is lost, 2 s when the second one is lost too, and twice that behind
  a poll with the same luck. When a callback never comes it is up to about 7 s.
- An init first reads away what an earlier open left unread in the device: 20 ms when there is nothing, a little more
  for each answer. It fails when a read ends in any other way, or when more than 16 answers come. An answer that arrives
  after that is not caught. An init that returns -4 still has a USB transfer outstanding: the caller must keep the
  instance's memory and the libusb reference (no `libusb_exit`) until a `pinedio_deinit` returns 0 or the process ends.
- The libusb callbacks only store a transfer's result; the failing call reports it after its wait
  (`<function>: IN|OUT transfer: ...` instead of `cb_in:` / `cb_out:` lines). Nothing is written while the USB
  mutex is held: lines are collected and written after the unlock, on a private dup of stderr, by a write that
  cannot wait for a reader and cannot end or stop the process (a pipe or terminal through a private non-blocking
  open of it, a socket with `MSG_DONTWAIT | MSG_NOSIGNAL`, a regular file appended as stderr is; SIGPIPE, SIGXFSZ
  and SIGTTOU blocked around the write). A line stderr cannot take whole is dropped and counted (a short write
  ends with a newline before the next line); the count, for the whole library, precedes the next line. errno is
  kept. So a full, closed or redirected stderr, a log file at its size limit or a background terminal never holds
  a call, the poll thread or `pinedio_deinit`. The newline after a short write is best-effort across threads. Not
  bounded: a log file on a stuck filesystem; and (theoretical) when another thread redirects or closes fd 2 during a
  line, the library's close of its stderr copy can be the last close of a TCP socket with `SO_LINGER` and unsent
  data (waits up to the linger time) or of a serial terminal with stopped output (waits for the drain, up to its
  `closing_wait`). libusb's own log is off (set `LIBUSB_DEBUG` to see it). "Failed to set CS pin." now goes to stderr, not stdout.
- One `pinedio_write_read` / `pinedio_transceive` moves at most `PINEDIO_SPI_MAX` (65536) bytes; a longer one
  returns -1 without a transfer. An empty one returns 0.
- A USB read error no longer ends the thread: `in_error` stays set until `pinedio_deinit`.
- The pin mode and state are per device; `pinedio_d_mode` / `pinedio_d_state` are the template an open starts
  from (`pinedio_seed_pin_state`).

# TODO

- Use clangformat for proper consistent formatting
- Add MSVC support
