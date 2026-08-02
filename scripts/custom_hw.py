Import("env")

board_config = env.BoardConfig()
# Keep the application below the flash region used by the EEPROM emulator.
board_config.update("upload.maximum_size", 262144)
