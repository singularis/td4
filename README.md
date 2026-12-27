# TD4 with ESP32

Probably the most stupid cloud in this world :(

Inspired by td4as.c [wuxx/TD4-4BIT-CPU](https://github.com/wuxx/TD4-4BIT-CPU/blob/master/software/td4as.c)

```
/* td4 assembly compiler */
/* may be the most stupid compiler in this world :( */
```

His GitHub: https://github.com/wuxx/TD4-4BIT-CPU

My GitHub: https://github.com/singularis/td4

Soldered TD4 4-bit CPU. The ESP32 replaces the program ROM, drives clock and reset, and serves the page.

Live board, the most stupid cloud: https://chater.singularis.work/td4/

Kit: https://github.com/wuxx/TD4-4BIT-CPU

## Files

- `td4.ino` — ESP32 sketch. Arduino wants this file inside a folder named `td4`.
- `page.html` — board page.
- `about.html` — About page.
- `place.html` — local page for placing switches on the photo. Not served by the ESP.
- `board.jpg`, `board_jpg.h` — board photo.
- `front.jpg`, `top.jpg`, `wires.jpg`, `back.jpg`, `photos_jpg.h` — photos on the About page.
- `page_gz.h` — gzip of `page.html` and `about.html`, included by the sketch.
- `td4-positions.json` — overlay positions on the photo.

## Wi-Fi

In `td4.ino` set `YOUR_WIFI_SSID` and `YOUR_WIFI_PASSWORD`. The ESP32 uses 2.4 GHz.

## Build

Arduino IDE, board ESP32 Dev Module. The sketch folder must contain `td4.ino`, `board_jpg.h`, `photos_jpg.h`, and `page_gz.h`.

After editing `page.html` or `about.html`, rebuild `page_gz.h` from those two files (gzip, then the byte arrays) and upload again.
