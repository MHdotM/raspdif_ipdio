# raspdif_ipdio

Bit-perfect software S/PDIF output on Raspberry Pi (**GPIO 21 / Pin 40**) with **native ALSA `snd-aloop` auto-rate switching**, **DVD-player idle carrier lock**, **bit-perfect clock-drift PLL**, and **quartz crystal calibration**.

Fork of [`mill1000/raspdif`](https://github.com/mill1000/raspdif), extended for the **`dnt IPdio mini` HiFi DAB+ / Webradio Hybrid Tuner** ([`MHdotM/IPdio_bridge`](https://github.com/MHdotM/IPdio_bridge)).

## Features

- **Native ALSA `snd-aloop` capture (`--alsa hw:Loopback,1,0`)**: Eliminates `arecord` pipes and fixed-rate resampling completely.
- **Automatic sample-rate & bit-depth switching**: Follows `snd-aloop` `PCM Notify` events (`22.05`–`192 kHz`, `16`/`24-bit` IEC 60958-3 Channel Status) with native `S16_LE`, `S24_3LE`, `S24_LE`, `S32_LE`, and `FLOAT_LE` support.
- **Click-free IEC 60958 lock-in**: Uses the IEC 60958 validity bit (`V=1` hardware DAC mute) during a 180 ms preroll, RAM pre-encoded fast switchover (~0.25 ms gap), and a 15 ms signal-triggered fade-in (100% bit-perfect thereafter).
- **Idle carrier lock (default)**: Keeps the S/PDIF carrier locked with pure digital zeros during zapping for 0 ms instant starts on same-rate streams (disable with `-d`).
- **Bit-perfect clock-drift PLL + DMA collision guard**: Disciplines `snd-aloop` via `PCM Rate Shift 100000` (critically damped PI controller) to match the Raspberry Pi hardware PCM clock without resampling, paired with ARM64-safe DMA transfers (`O_SYNC` `/dev/mem`).
- **Quartz crystal calibration (`--clock-ppm <PPM>`)**: Compensates the Raspberry Pi `PLLD` quartz offset to ~±1 ppm accuracy.
- **Backwards-compatible**: Legacy `stdin` / file mode (`-i`, `-r`, `-f`) continues to work unchanged.

## Hardware

S/PDIF output is generated on **GPIO 21 (Header Pin 40)** at 3.3 V logic level:
- **Optical (TOSLINK)**: Drive a 3.3 V TOSLINK transmitter module (e.g. TOTX147 / PLT133) directly from Pin 40.
- **Coaxial (75 Ω)**: Use a simple resistor voltage divider + decoupling capacitor to bring 3.3 V down to ~0.5 Vpp:

![S/PDIF Coax Voltage Divider](./raspdif_divider.png)

## Build & Install (Raspberry Pi OS / Debian ARM64 & 32-bit)

```bash
apt update && apt install -y clang libasound2-dev make git
git clone https://github.com/MHdotM/raspdif_ipdio.git
cd raspdif_ipdio
make
make install
```

### Enable `snd-aloop` & Systemd Service

```bash
echo "snd-aloop" > /etc/modules-load.d/raspdif.conf
modprobe snd-aloop
cp asound.conf /etc/asound.conf
cp raspdif.service /etc/systemd/system/raspdif.service
systemctl daemon-reload
systemctl enable --now raspdif.service
```

Any ALSA application playing to `default` (or `hw:Loopback,0,0`) will now output bit-perfect S/PDIF on Pin 40 with automatic sample-rate switching.

## CLI Options

| Option | Description |
| --- | --- |
| `-a, --alsa DEVICE` | Direct ALSA `snd-aloop` capture mode (e.g. `hw:Loopback,1,0`) |
| `-p, --clock-ppm PPM` | Pi quartz calibration offset in ppm (`-500`..`+500`, positive if crystal runs fast) |
| `-r, --rate RATE` | Sample rate (stdin/file mode) or initial idle carrier rate (`--alsa` mode, default `48000`) |
| `-f, --format FORMAT` | `s16le` or `s24le` (stdin/file mode only) |
| `-d, --disable-pcm-on-idle` | Turn off S/PDIF carrier when idle instead of digital-zero lock |
| `-c, --dma-channel N` | DMA channel (default `10` on Pi 4, `13` otherwise) |
| `-v, --verbose` | Enable debug logging |

## Optional: Calibrating Your Pi Quartz (`--clock-ppm`)

After ~10 minutes of continuous 48 kHz playback (with NTP synced), inspect the settled `snd-aloop` PLL shift:

```bash
amixer -c Loopback contents | awk '/^numid=57,/{p=3} p>0{print; p--}'
```

Each step below `100000` equals `+10 ppm` (crystal running fast); each step above `100000` equals `-10 ppm` (crystal running slow).
For example, if it settles around `99999` (`~+10..11 ppm`), add `--clock-ppm 11` to `ExecStart` in `/etc/systemd/system/raspdif.service` and restart the service so `PCM Rate Shift 100000` locks straight onto `100000`.

## Credits & License

Based on [`mill1000/raspdif`](https://github.com/mill1000/raspdif). See [`LICENSE.md`](./LICENSE.md).
