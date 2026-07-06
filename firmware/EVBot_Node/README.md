# Nucleo F446RE node

STM32CubeIDE project (F446RE, FreeRTOS, HAL). This folder contains `Core/`
only — copy your full CubeIDE project here (including `.ioc`, `Drivers/`,
`Middlewares/`, `.project`, `.cproject`, `STM32F446RETX_FLASH.ld`) before the
first commit, or open this `Core/` inside your existing project.

## ST VL53L0X API (required, not redistributed)

Download **STSW-IMG005** from st.com and copy:
- `Api/core/inc/*`      -> `Core/Inc/`
- `Api/core/src/*.c`    -> `Core/Src/`
- `Api/platform/inc/*`  -> `Core/Inc/`

Do **NOT** add ST's `Api/platform/src/vl53l0x_platform.c` (or any file that
includes <windows.h>) — this repo's `Core/Src/vl53l0x_platform.c` is the
STM32-HAL replacement. The `.gitignore` keeps ST files out of commits.
