all:
	.venv/bin/mpremote connect /dev/ttyUSB0 repl

upload:
	.venv/bin/mpremote connect /dev/ttyUSB0 fs cp config.py main.py :
	.venv/bin/mpremote connect /dev/ttyUSB0 fs cp lib/sx127x.py :lib/
	.venv/bin/mpremote connect /dev/ttyUSB0 reset