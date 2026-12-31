# ESP32-C3 Battery Monitor

Окремий проєкт PlatformIO для вимірювання трьох накопичених напруг 3S. GPIO0, GPIO1 та GPIO3 підключаються через окремі дільники до B1, B2 та B3. GND C3 підключений до B− батареї. Повна схема й обмеження є в [документації](../../docs/WIRING_3S_C3.md).

Скопіюйте include/config.example.h в include/config.h і задайте Wi-Fi та OTA_PASSWORD. Після перевірки монтажу встановіть ENABLE_CELL_ADC 1. Калібрування DIVIDER_GAIN у src/main.cpp відповідає тестовому стенду, тому звірте свої показники мультиметром.

Перше завантаження через USB виконайте командою pio run -e usb -t upload. Для OTA змініть upload_port у platformio.ini на IP C3. За замовчуванням Upload використовує OTA і пароль із config.h. Доступні / та /api/cells. Не зберігайте локальний config.h у Git.
