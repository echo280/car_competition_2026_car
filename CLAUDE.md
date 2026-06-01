# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an embedded robotics project for the Infineon TC264 microcontroller that controls a 4-wheel mecanum chassis. The project implements dual-loop PID control for precise mobile robot navigation with IMU-based orientation control and encoder feedback.

## Build System

**Primary IDE**: TASKING ADS (Automotive Development Studio) v1.10.2

**Build Commands**:
- `make all` - Build the project (creates `.elf` and `.hex` files in `Debug/` directory)
- `make clean` - Clean build artifacts
- Use TASKING ADS GUI for full project management

**Build Artifacts**:
- `Debug/Seekfree_TC264_Opensource_Library.elf` - ELF executable
- `Debug/Seekfree_TC264_Opensource_Library.hex` - Flashable HEX file

**Project Files**:
- `.project`, `.cproject` - TASKING ADS project configuration
- `AURIX修改工程名称.bat` - Batch script to rename the project
- `删除临时文件.bat` - Clean temporary build files

## Architecture

### Hardware Architecture
- **Microcontroller**: Infineon TC264D (dual-core TriCore)
- **Chassis**: 4-wheel mecanum configuration
- **Motors**: 4 DC motors with PWM control (17kHz frequency)
- **Encoders**: Quadrature encoders on each wheel (TIM2, TIM3, TIM4, TIM5)
- **IMU**: ICM20602 6-axis sensor (3-axis accelerometer + 3-axis gyroscope)
- **Communication**: Serial UART (DEBUG_UART - UART0, P14_0/P14_1, 115200 baud)

### Control System Architecture

**Dual-Loop Control Structure**:
- **Outer Loop**: Angle control using position PID
  - Input: Target angle vs current Yaw from IMU
  - Output: Angular velocity command (omega)
- **Inner Loop**: Motor speed control using velocity PID
  - Input: Target wheel speed vs encoder feedback
  - Output: PWM duty cycle

**Kinematics**: Mecanum wheel resolution for omnidirectional movement
- motor1_speed =  vx + vy + omega   // Front-left
- motor2_speed =  vx - vy - omega   // Front-right  
- motor3_speed =  vx - vy + omega   // Rear-left
- motor4_speed =  vx + vy - omega   // Rear-right

### Directory Structure

```
├── code/                    # Main application code
│   ├── button.c/h           # Button input handling
│   ├── control.c/h          # Chassis control system
│   ├── data_link.c/h        # Serial communication protocol
│   ├── encoder.c/h          # Encoder reading & filtering
│   ├── IMU_jiesuan.c/h     # IMU data processing
│   ├── motor.c/h           # Motor PWM control
│   ├── my_bsp.c/h          # Board support package
│   ├── pid.c/h             # PID controllers
│   ├── pit_timer.c/h        # Timer configuration
│   ├── cpu0_main.c/h       # Core 0 main program
│   └── isr.c/h            # Interrupt service routines
├── libraries/              # Hardware abstraction layer
│   ├── zf_driver/          # Low-level hardware drivers
│   ├── zf_device/          # High-level device drivers
│   ├── zf_common/          # Common utilities & headers
│   ├── zf_components/      # Application components
│   └── infineon_libraries/ # Official Infineon SDK
└── user/                  # User-specific files
```

### Key Files to Understand

**`libraries/zf_common/zf_common_headfile.h`**: Master include file that includes all necessary headers. This is the "central hub" for understanding the entire library structure.

**`code/control.c/h`**: Core chassis control implementation. Contains the kinematics resolution and dual-loop control logic.

**`code/pid.c/h`**: Multiple PID controller implementations for different control loops (motor speed, angle, position).

**`code/data_link.c/h`**: Custom serial protocol for remote control and status reporting.

**`user/isr.c/h`**: Interrupt service routines including PIT timer interrupts and external interrupts.

## Important Pin Assignments

**Motors** (defined in `code/motor.h`):
- Motor 1: PWM=ATOM0_CH5_P02_5, DIR=P02_4 (Front-left)
- Motor 2: PWM=ATOM0_CH7_P02_7, DIR=P02_6 (Front-right)  
- Motor 3: PWM=ATOM0_CH3_P21_5, DIR=P21_4 (Rear-left)
- Motor 4: PWM=ATOM0_CH1_P21_3, DIR=P21_2 (Rear-right)

**Encoders** (see `libraries/zf_driver/zf_driver_encoder.h`):
- Encoder 1: TIM2 (QUAD) - TIM2_ENCODER_CH1_P00_7/P00_8
- Encoder 2: TIM3 (DIR)  - TIM3_ENCODER_CH1_P02_6/P02_7
- Encoder 3: TIM4 (QUAD) - TIM4_ENCODER_CH1_P02_8/P00_9
- Encoder 4: TIM5 (DIR)  - TIM5_ENCODER_CH1_P21_7/P21_6

**IMU** (ICM20602):
- Uses SPI0 at 10MHz
- CLK=P20_11, MOSI=P20_14, MISO=P20_12, CS=P20_13

**Communication**:
- DEBUG_UART: UART0 (P14_0/P14_1, 115200 baud)

**Critical Pins to Avoid** (see `尽量不要使用的引脚.txt`):
- P14.2, P14.3, P14.4, P14.5, P14.6, P10.5, P10.6 (Boot pins)
- P20.2 (Not available in standard mode)
- P21.6 (TC264DA specific limitation)

## Development Workflow

### Adding New Features
1. Add hardware initialization to appropriate function in `code/` files
2. Define pins in header files (see existing patterns)
3. Add interrupt handlers in `user/isr.c` if needed
4. Update `libraries/zf_common/zf_common_headfile.h` if adding new modules

### Modifying PID Controllers
- PID parameters are defined in `code/pid.c` and can be tuned at runtime
- Multiple PID structures exist for different control loops
- Each PID structure uses different forms (position vs velocity)

### Communication Protocol
- Frame format: `HEAD1 HEAD2 CMD LEN DATA[0..LEN-1] CHECKSUM`
- Commands defined in `code/data_link.h`
- Use `dl_send_frame()` for sending data, `dl_process()` for processing received frames

### Timing and Interrupts
- Main control loops run in PIT timer interrupts (10ms typical)
- IMU data should be read in dedicated timer interrupt (1ms typical)
- Encoder reading happens in control loop interrupt
- All critical control code should be interrupt-based for timing consistency

## Library Structure

**`zf_driver/`**: Low-level hardware drivers
- ADC, DMA, encoder, flash, GPIO, PIT, PWM, SPI, UART, timers
- Direct hardware register access

**`zf_device/`**: High-level device drivers  
- Sensors (ICM20602, other IMUs)
- Displays (IPS114, IPS200, OLED, TFT)
- Communication (Bluetooth, GNSS, WiFi)

**`zf_common/`**: Utilities and shared code
- FIFO buffers, debugging utilities, math functions
- Clock configuration, interrupt management

## Testing and Debugging

**Debug Output**: Use DEBUG_UART (UART0) with `printf()` or seekfree assistant functions

**Virtual Oscilloscope**: Library includes `zf_device_virtual_oscilloscope.c` for real-time debugging

**LED Indicators**: Beep on P33_10 can be used for simple status indication

## Common Issues

1. **Encoder noise**: Encoder values are filtered using low-pass filters in `code/encoder.c`
2. **Motor stall protection**: Automatic motor stop if encoder values exceed threshold (1000 ticks)
3. **Float calculation**: Control algorithms use float for precision, conversion to integer for PWM output
4. **Interrupt nesting**: TC264 supports nested interrupts - use `interrupt_global_enable(0)` in ISR handlers

## Version Information

Current library version: V3.4.1 (see `libraries/doc/version.txt` for detailed changelog)

**Key recent changes**:
- V3.4.x: Optimized communication timing, improved printf redirection
- V3.3.x: Added 660rx encoder support, improved documentation
- V3.2.x: Added RTK support, improved UART/FIFO handling

## Licensing

This project uses the SeekFree TC264 Open Source Library released under GPL3.0. See `libraries/LICENSE` and `libraries/doc/GPL3_permission_statement.txt` for details.