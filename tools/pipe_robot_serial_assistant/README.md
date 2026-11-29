# PipeRobot F405RGT6 Serial Assistant

This is a project-local copy of Serial Protocol Tester App 1.4.1. The original desktop copy is not modified. The app defaults to this project's `tests/serial_protocol_assistant/pipe_robot_protocol.json` and writes traffic logs under `build/pipe-robot-gui-runs/`.

## Start

Run `tools/pipe_robot_serial_assistant/launch.ps1` from PowerShell or create a shortcut to it. On first launch it creates a local Python environment and installs the two dependencies listed in `app/requirements.txt`. It does not request administrator rights.

Select the **STM32 host-command UART** connected to the PC, use the baud rate loaded from the project protocol, and open the port. The checked **Auto heartbeat** option sends the project's `HEARTBEAT` request every 100 ms while connected in Host + Serial mode. The heartbeat refreshes the STM32 communication watchdog and has no ordinary response. Unchecking it stops the scheduler; closing the port also stops it.

Every connected session gets a `traffic.jsonl` file containing session metadata and each TX/RX frame (time, direction, command, byte count, raw hex, and decode schema). The **Export log** button exports the currently visible in-memory entries; clearing the table does not delete the session file.

## Scope and safety

- The JSON is the **PC-to-STM32 host protocol**. It is not the motor driver's internal Modbus register protocol. This app cannot read driver configuration registers unless the firmware explicitly implements a host command that proxies those registers.
- Connect to the UART that firmware uses for host commands. Do not select the UART-to-RS485 adapter connected to the three motor drives as though it were the MCU host UART.
- Only heartbeat is sent automatically. Other commands remain manual. Do not issue `enable`, movement, auxiliary direction, or watchdog-clear commands until the motor is mechanically secured and the hardware emergency stop is available.
- The internal virtual link is for protocol/UI simulation only. It does not prove electrical UART/RS485, MCU firmware behavior, motor response, or physical stop.
- This GUI is a protocol tool, not the project's safety-gated hardware acceptance wizard. A valid TX log is evidence that the PC wrote bytes, not proof that the MCU received them.

## PWM motor wiring for this board

The root `启动串口协议监视器.bat` launches this assistant with the project protocol. The pin assignment changes no command IDs or payloads: grinder commands use axis 4; linked vehicle commands use axis 0. Each vehicle PWM input receives its own wire with the same duty target.

| Function | MCU pins | Board connector |
|---|---|---|
| Vehicle PWM group 1 / group 2 | PB8 / PB9, TIM4_CH3 / CH4, 20 kHz | Upper header B8 / B9 |
| Vehicle direction group 1 | PC0 / PC1 | Upper header C0 / C1 |
| Vehicle direction group 2 | PC2 / PC3 | Upper header C2 / C3 |
| Vehicle signal ground | GND | Upper header GND |
| Grinder PWM | PB0, TIM3_CH3, 20 kHz | Existing TIM3_CH3 connector |
| Grinder direction | PA4 / PA5 | Lower header A4 / A5 |

The firmware initializes direction outputs low and PWM duty to zero. Both `BOARD_GRINDER_PWM_VERIFIED` and `BOARD_VEHICLE_PWM_VERIFIED` remain 0 in `Core/Board/board_pwm_config.h`; motion returns `NOT_CONFIGURED` until the corresponding hardware has been verified. An accepted command never proves RPM or mechanical standstill. Confirm each driver's input truth table, PWM behavior and vehicle forward polarity with lifted wheels before enabling its verification switch.

## Source

The app source and upstream license are included in `app/` and `UPSTREAM-LICENSE`. Project-specific changes are in `app/serial_console.py`.
