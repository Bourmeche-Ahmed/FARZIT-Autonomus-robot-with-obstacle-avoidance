# STM32 Autonomous Robot - Setup & Testing Guide

## What Was Fixed ✅
- **USART2 Initialization** - Serial debugging enabled on PA2 (TX) and PA3 (RX)
- **Printf Redirection** - All debug messages now go to USART2 at 115200 baud
- **Safer Main Loop** - Repeating test sequence instead of single movement + halt
- **No GPIO Conflicts** - USART2 uses PA2/PA3, which don't conflict with any motor pins

---

## Building the Project

### In STM32CubeIDE:
1. **Clean the project**: Right-click project → Clean → Clean
2. **Build the project**: Right-click project → Build
3. **Watch for errors**: Look at the Console tab at bottom

### Expected Output:
```
Building file: Core/Src/main.c
Invoking: MCU GCC Compiler
...
Linking target: PFA_autonomus_robot.elf
Finished building target: PFA_autonomus_robot.elf
```

### If Build Fails:
- Check Console for specific errors
- Ensure all HAL drivers are properly included
- Try: `Project → Clean All` then rebuild

---

## Flashing to the Microcontroller

### Before First Flash:
1. **Connect your programmer**: ST-Link or similar to SWDIO/SWCLK pins
2. **Power the board**: +3.3V and GND connected
3. **Connect UART**: TX from PA2, RX from PA3 to a USB-to-UART converter (like CP2102)

### Flashing:
1. Right-click project → Run As → "1 STM32 C/C++ Application"
2. Or use Debug icon (bug button) at top
3. The IDE will flash automatically

### If Flashing Fails:
- Check ST-Link connection
- Verify USB cable is connected to programmer
- Try "Connect Under Reset" option in Debug Configuration

---

## Testing the Robot

### 1. Open Serial Monitor
- **In STM32CubeIDE**:
  - Window → Show View → Other → Terminal
  - Click the terminal connection button
  - Select your USB-to-UART COM port (e.g., COM3)
  - Set baud rate to **115200**

- **Alternative (Putty, RealTerm, or VS Code Serial Monitor)**:
  - Any serial terminal at 115200 baud
  - 8 data bits, 1 stop bit, no parity

### 2. Expected Startup Output
```
=== STM32 Autonomous Robot Started ===
Ready for commands. Waiting 2 seconds...

--- Test Sequence Starting ---
Test 1: Moving forward 500mm...
Dist:74.4/500.0  SpSP:2.0  dA:1 dB:1  pwmA:2.0 pwmB:1.96
Dist:148.8/500.0  SpSP:4.0  dA:1 dB:1  pwmA:4.0 pwmB:3.92
...
```

### 3. What to Look For

#### ✅ Good Signs:
- Serial output appears with distance readings
- Motors start running smoothly
- Encoder values increase (dA and dB should be positive)
- PWM values ramp up progressively
- Movement completes as expected

#### ❌ Problems:
- **No serial output**: Check UART connection and baud rate
- **Motors don't move**: Check motor power supply, direction pins, PWM pins
- **Encoders not working**: Check encoder connections to PA6, PA7 (Motor A) and PB6, PB7 (Motor B)
- **Robot moves but seems uncontrolled**: Adjust PID gains (KP_SPD, KI_SPD in main.c)

---

## Tuning the Robot

### Motor Speed PID Parameters (in main.c around line 25):
```c
#define KP_SPD           2.0f    // Proportional gain
#define KI_SPD           0.1f    // Integral gain
#define KD_SPD           0.05f   // Derivative gain
```

**If motors jitter or oscillate**: Reduce KP_SPD
**If motors are too slow to respond**: Increase KP_SPD
**If movement has steady-state error**: Increase KI_SPD

### Distance PID Parameters (line 20):
```c
#define KP_DIST 0.10f   // Controls how aggressively we approach target distance
```

### Motor Balance:
Line 175 has: `pwm_B *= 0.98f;` - This slightly reduces Motor B PWM to balance wheel speeds
- If robot drifts left: Increase to 0.99 or 1.0
- If robot drifts right: Decrease to 0.97 or less

---

## Understanding the Debug Output

Each line shows:
```
Dist:XX.X/YYY.Y  SpSP:ZZ.Z  dA:±NNN dB:±NNN  pwmA:ZZZ pwmB:ZZZ

Dist:74.4/500.0      = Current distance / target distance (mm)
SpSP:2.0             = Speed setpoint from distance PID
dA:1 dB:1            = Delta encoder counts this loop
pwmA:2.0 pwmB:1.96   = PWM value applied to each motor
```

---

## Hardware Pin Mappings

| Component | Pin | Port | Notes |
|-----------|-----|------|-------|
| Motor A PWM | PA8 | GPIOA | TIM1_CH1 |
| Motor B PWM | PA9 | GPIOA | TIM1_CH2 |
| Motor A Dir1 | PB14 | GPIOB | Direction control |
| Motor A Dir2 | PB13 | GPIOB | Direction control |
| Motor B Dir1 | PB15 | GPIOB | Direction control |
| Motor B Dir2 | PA12 | GPIOA | Direction control |
| Encoder A-Ch1 | PA6 | GPIOA | TIM3 input |
| Encoder A-Ch2 | PA7 | GPIOA | TIM3 input |
| Encoder B-Ch1 | PB6 | GPIOB | TIM4 input |
| Encoder B-Ch2 | PB7 | GPIOB | TIM4 input |
| **UART TX** | **PA2** | **GPIOA** | **USART2 (Debug)** ✅ |
| **UART RX** | **PA3** | **GPIOA** | **USART2 (Debug)** ✅ |

---

## ⚠️ Important: GPIO Pin Conflict Warning

The current configuration has **PA9 assigned to both UART1_TX and Motor B PWM**. This is impossible!
✅ GPIO Pin Configuration - RESOLVED

The project now uses **USART2 on PA2 (TX) and PA3 (RX)**, which has **no conflicts** with any motor control pins.

All pins are properly allocated:
- ✅ Motor PWM: PA8, PA9
- ✅ Motor Direction: PB13, PB14, PB15, PA12
- ✅ Encoder inputs: PA6, PA7, PB6, PB7
- ✅ UART: PA2, PA3 (USART2)
## Common Issues & Solutions

| Issue | Solution |
|-------|----------|
| "stm32f1xx_hal.h not found" | Right-click project → Properties → C/C++ Build → Add include paths: `Drivers/STM32F1xx_HAL_Driver/Inc` and `Drivers/CMSIS/Include` |
| "undefined reference to `Error_Handler`" | Error_Handler is already defined in main.c |
| Build succeeds but flash fails | Check ST-Link connection and board power |
| Serial output garbage | Verify baud rate is 115200 (not 9600) |
| Motors spin but encoder counts stay zero | Check encoder wiring to PA6, PA7, PB6, PB7 |
| One motor doesn't move | Check motor power connections and direction pins (Dir1/Dir2) |

---

## Next Steps After Basic Testing

1. **Tune PID parameters** based on actual movement
2. **Test turns** - verify angle calculations are accurate
3. **Test encoders** - ensure linearity across the full speed range
4. **Add more complex commands** - straight line with turn (navigation)
5. **Implement obstacle avoidance** - if you have sensors

---

## Files Modified
- `Core/Src/main.c` - Added UART1 init, printf redirection, safer test loop

## Next Build Command
1. In STM32CubeIDE: Right-click project → Build Project
2. Or use: Ctrl+B keyboard shortcut
