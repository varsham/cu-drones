# cu-drones

ESP32-S3 flight controller using an ICM-42688-P over SPI (SCK 12, MISO 13, MOSI 11, CS 10).

`bringup/` gets data off the sensor, `plotting/` streams it and plots it, `on_esc/` drives the esc one step at a time. `~old_attitude/` is earlier attitude work kept for reference.

next: radio without the esc: bringup/listen, then plotting/radio_cube (cube + what the motors would get). props off. on_esc in order: esc_link (esc answers back, nothing spins), spin_one, spin_all (check corners + directions), gyro_mix (rock it, the side that dips speeds up), radio_mix (same, throttle + sticks from bringup/beacon, arm switch + failsafe).
