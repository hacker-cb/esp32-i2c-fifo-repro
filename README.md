# ESP32: I2C master read returns a wrong byte when an interrupt arrives during the RX FIFO read

A reproducer for esp-hal on the ESP32.

## Hardware

An ESP32 with an MCP4725 on I2C0: SDA on GPIO32, SCL on GPIO33, with pull-ups. This is the wiring
of the `esp32-jtag` HIL runner of esp-hal.

For another I2C device, change `ADDRESS`, `SETUP`, `PREFIX`, `LEN` and the pins in `src/main.rs`.
The device must return the same bytes on each read. Longer reads show the defect more often.

## Run

```text
cargo run --release
```

The firmware makes a reference read, then reads the device again and again while a TIMG0 interrupt
at priority 1 fires every 10 to 37 µs. It compares each read with the reference and prints the
counts about once per second. Our run, with 128-byte reads of an FM24CL64B FRAM instead of the
MCP4725:

```text
INFO - 588 s: 190400 reads, 20102 bad, 0 bus errors
```

With the defect, `bad` grows. Without it, `bad` stays at 0.
