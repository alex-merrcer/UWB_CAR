# Legacy Inventory

The active `stm32f103rct6_UWB` control stack now lives under `HARDWARE/ADC`, `HARDWARE/CAN`, `HARDWARE/GY95T`, `HARDWARE/STEPPER`, `HARDWARE/TASK`, `HARDWARE/WIRELESS`, `HARDWARE/usart2`, `SYSTEM`, and `USER`.

The following old implementation branches were moved here to keep the current mainline clean:

- `CAN/ZDT_X42_V2.*`
- `CarAngle/carangle.*`
- `LCD/*`
- `receive/*`
- `TASK/kalman_filter.*`
- `TASK/RTOS_DEMO.*`
- `TASK/uwb_driver.*`

These files are preserved only for historical reference and are not part of the active Keil build.
