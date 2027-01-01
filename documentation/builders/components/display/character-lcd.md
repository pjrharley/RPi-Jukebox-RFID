# Now-playing display (character LCD)

A character LCD shows what is playing, from the local library or Spotify: the title with a
play/pause symbol and the artist. Long text scrolls. The backlight goes off after a while without
playback and comes back on when playback starts.

Supported are LCDs with an HD44780 controller behind a PCF8574 I²C adapter, sold as "1602 I2C"
(16x2) or "2004 I2C" (20x4) modules. 4-row displays also show the album and the play time.

## Wiring

| LCD adapter | Raspberry Pi |
| ----------- | ------------ |
| GND | GND, e.g. pin 6 |
| VCC | 5 V, pin 2 or 4 |
| SDA | GPIO 2 (SDA), pin 3 |
| SCL | GPIO 3 (SCL), pin 5 |

> [!NOTE]
> The adapter pulls SDA and SCL up to its supply voltage. Use GPIO 2 and 3: their pull-up
> resistors on the Pi keep the level close to 3.3 V. Do not use a software I²C bus on other
> pins without a level shifter. GPIO 3 is then no longer free for a button, e.g. a wake-up button.

If the display lights up but shows nothing, turn the contrast potentiometer on the adapter.

## Set up

1. Enable I²C: `sudo raspi-config nonint do_i2c 0` (or add `dtparam=i2c_arm=on` to
   `/boot/firmware/config.txt`), then reboot.
2. Install the libraries into the Jukebox's virtual environment:

   ```bash
   cd ~/RPi-Jukebox-RFID
   .venv/bin/pip install -r src/jukebox/components/display/requirements.txt
   ```

3. Optionally, check that the display answers: `i2cdetect -y 1` (package `i2c-tools`) usually
   shows it at `27` or `3f`.
4. Add the module and its settings to `shared/settings/jukebox.yaml` and restart the Jukebox:

   ```yaml
   modules:
     named:
       # ... the existing modules
       display: display
   display:
     enable: true
     type: hd44780_i2c
     i2c_bus: 1
     # auto tries 0x27 and 0x3F
     i2c_address: auto
     cols: 16
     rows: 2
     # Seconds without playback until the backlight goes off (0: always on)
     backlight_timeout: 60
     # Shown while nothing plays
     idle_text: Phoniebox
     # Seconds per scroll step of long text
     scroll_interval: 0.4
     # Seconds a changed volume is shown (0: never)
     volume_seconds: 2
     # Shown for goodbye_seconds when the Pi powers off or reboots
     shutdown_text: Shutting down...
     reboot_text: Restarting...
     goodbye_seconds: 2
   ```

When the Pi powers off or reboots, however it was started (a shutdown card, the idle timer or
`sudo shutdown`), the display shows *Shutting down...* or *Restarting...* for two seconds. It then
clears the display and switches its backlight off, as it stays powered while the Pi is halted. When
only the Jukebox restarts, it clears the display right away.

## Volume

When the volume changes, by a knob, a card or the Web App, the last two rows show it with a bar for
two seconds, and the backlight comes on. Set `volume_seconds` to change how long, or to `0` to
switch this off.

## Characters

Character LCDs only have plain ASCII letters. Accented letters are shown without their accent
(`é` as `e`, `ß` as `ss`), and characters without an ASCII equivalent as `?`.
