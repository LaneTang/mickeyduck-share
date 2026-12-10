# MickeyDuck datasheet supplement

Added 2026-11-29 to the School Drive datasheets folder. Original four files were left in place and were not edited.

## Added files

- [FEETECH_SCS_Protocol_official-text.md](https://docs.google.com/document/d/1Jrb31GkDfj-J2lZCbNo9CBM_tiQQZVMc/edit?usp=drivesdk&ouid=111622461176722770588&rtpof=true&sd=true)
- [FEETECH_STS_Register_Manual_official-text.md](https://docs.google.com/document/d/1A2YErSXk27C6CjNAOnG1Jg-Nm-c1OPWN/edit?usp=drivesdk&ouid=111622461176722770588&rtpof=true&sd=true)
- [Raspberry_Pi_5_Official_Product_Brief.pdf](https://drive.google.com/file/d/1fnyTx9N8TU_eI7eXCIyf1pNlyyNLGQSq/view?usp=drivesdk)
- [Adafruit_BNO055_Integration_Guide.pdf](https://drive.google.com/file/d/1M4YLauxdzHUUKpJiP4dKHxjjmP1IvR0O/view?usp=drivesdk)
- [MickeyDuck_Hardware_Adaptation_Notes_2026-11-29.pdf](https://drive.google.com/file/d/13K-ThLtyXPIR9z-hnjlaOEONwrRNAeJS/view?usp=drivesdk)
- [MickeyDuck_Hardware_Adaptation_Notes_2026-11-29.md](https://docs.google.com/document/d/1D5mFWMLG8sp1ve4YER-tV9ebLr8O4K51/edit?usp=drivesdk&ouid=111622461176722770588&rtpof=true&sd=true)

## Provenance and use

- Feetech SCS protocol v1.0: official electronic Markdown body retrieved unchanged from http://longbos.com:9009/workflow/yf-specification/getQr/2506ba160b93 ; public viewer http://doc.feetech.cn/#/f?q=2506ba160b93 .
- Feetech STS register manual v1.1: official electronic Markdown body retrieved unchanged from http://longbos.com:9009/workflow/yf-specification/getQr/2506abfb1cb0 ; public viewer http://doc.feetech.cn/#/f?q=2506abfb1cb0 .
- The Feetech files are manufacturer electronic-text snapshots, not manufacturer-issued PDF documents. Generic STS defaults do not supersede HD1910-specific firmware and mode information.
- Raspberry Pi product brief: https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf . Original downloaded PDF bytes preserved.
- Raspberry Pi configuration and I2C setup: https://www.raspberrypi.com/documentation/computers/configuration.html .
- Raspberry Pi GPIO, power and interfaces: https://www.raspberrypi.com/documentation/computers/raspberry-pi.html .
- Adafruit BNO055 guide: https://cdn-learn.adafruit.com/downloads/pdf/adafruit-bno055-absolute-orientation-sensor.pdf . Original downloaded PDF bytes preserved. Adafruit breakout examples and legacy Raspberry Pi workarounds need validation for our actual BNO055 breakout and Pi 5.
- Project notes are our analysis, not a manufacturer specification or hardware validation. PDF and editable Markdown versions contain the same note text.
- Camera candidate: Mickey17 wrist camera. Exact model remains unconfirmed; no camera datasheet was fabricated or added.


## Snapshot metadata

- SCS通信协议: publisher version 1.0; backend last-modified 2026-10-08T11:29:59+00:00.
- 磁编码STS内存表手册: publisher version 1.1; backend last-modified 2026-11-12T08:10:44+00:00.

## SHA-256 of uploaded source files

- `Adafruit_BNO055_Integration_Guide.pdf`: `a625a9b56ae018bce2cd1eeb2228fb40d9f23e7cbdb7db214484284b0caab57e`
- `FEETECH_SCS_Protocol_official-text.md`: `e842aa2d3630909cc5bdee4795ca5060ea72a4c53a9ae9969e3734da8531fa2f`
- `FEETECH_STS_Register_Manual_official-text.md`: `eb62b5b4791d1ce9ef4a57a610fb9324170c79a7fd923bee531d3159565460b9`
- `MickeyDuck_Hardware_Adaptation_Notes_2026-11-29.md`: `1046c4ed6bd1eb947d4c0f537aa24593e4564b3bace8bb9e07bc16eb970c2d44`
- `MickeyDuck_Hardware_Adaptation_Notes_2026-11-29.pdf`: `d86ad3d9d0e92118288dee4cf0ee15c671084617e9e3b22ebcafcbdd14dc449c`
- `Raspberry_Pi_5_Official_Product_Brief.pdf`: `f1ca525452e6fa4e9592a6705e41fb811bf12709d0605fd7cc2099c1b25534f3`

## Added 2026-12-10: IMU is a BNO08x (GY-BNO08X board), not a BNO055

The BNO055 files above stay for reference; the IMU on the robot is the CEVA BNO085 (board GY-BNO08X).
Downloaded from CEVA's site, original PDF bytes preserved:

- `CEVA_BNO08X_Datasheet_1000-3927_v1.17.pdf` (59 pages): pins, I2C address 0x4A/0x4B, SHTP header and channels,
  H_INTN rules. https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf
- `CEVA_SH-2_Reference_Manual_1000-3625_v1.9.pdf` (95 pages): report IDs, Set Feature, Q points (gyro Q9, gravity Q8).
  https://www.ceva-ip.com/wp-content/uploads/SH-2-Reference-Manual.pdf
- `CEVA_SH-2_SHTP_Reference_Manual.pdf` (8 pages): transport protocol. https://www.ceva-ip.com/wp-content/uploads/SH-2-SHTP-Reference-Manual.pdf

SHA-256:
- `CEVA_BNO08X_Datasheet_1000-3927_v1.17.pdf`: `34ac0ca1dda8fb0ecf347b35042bb32d22c953b127a0e414852213edc2c502ca`
- `CEVA_SH-2_Reference_Manual_1000-3625_v1.9.pdf`: `dfa74afa12177982428574ef6a60df0009f32ff8ea339e44db37442e9066b984`
- `CEVA_SH-2_SHTP_Reference_Manual.pdf`: `3a5accc0659b173654d49a8cb91cd123db52cc08f72313cf25592f310d90a553`
