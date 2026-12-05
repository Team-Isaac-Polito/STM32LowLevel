# Host tests: Dynamixel request interface and motor FSMs

Run from the repository root on Linux:

    sh STM32LowLevel/tests/dma_fsm/run.sh

The native C++17 tests compile the actual request library and application FSMs
against a deterministic DMA/CRC/servo-register mock. The arm test maps a mock
blank flash page at the firmware's home-position address.

The protocol tests cover request ownership, two independent USART contexts,
ID-ordered results, packet stuffing, hardware-error Alert responses, partial
replies on timeout, admission failure, and duplicate IDs. Module smoke tests
exercise startup, grouped telemetry, motion, stop, beak/cable control, reboot,
and torque-off in the three module configurations.

These tests do not exercise STM32 DMA registers, IRQ timing, flash programming,
motor mechanics, or real-time scheduling. ARM builds and controlled PCB tests
remain required.
