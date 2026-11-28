# CjBoFu1 MODBUS teszter – BoilerNode

A CjBoFu1 panel (AT91SAM3X8E, Arduino Due kompatibilis) MODBUS RTU masterként teszteli a
**BoilerNode**-ot (a VoltieMeterből átalakított bojlervezérlő, slave **0x0C**, 9600 baud).

## Bekötés

| Jel | CjBoFu1 | Megjegyzés |
|---|---|---|
| RS485 A/B | **J7** (1 = GND, 2 = B, 3 = A) | U5 75LBC176, JMP2 = 100 Ω lezárás |
| UART | `Serial1` (TxD1 = D18, RxD1 = D19) | a CjBoFu2-vel ellentétben NEM a UART0 |
| DE + /RE | RS485_DEnRE = **PA15 = D24** | HIGH = adás |
| Konzol | Native USB (`SerialUSB`) | a terminálban DTR kell |

Gombok, LCD (ST7735: CS = 10, DC = 44, RST = 3) és RGB LED ugyanaz, mint a CjBoFu2-n.

## Build / feltöltés

```
pio run
pio run -t upload --upload-port COMx
```

## Kezelés

LCD: azonosító, FW, hőmérséklet, PT100 nyers érték, áram, forrás + visszajelzés, relé, coilok,
kommunikációs számlálók, az utolsó önteszt eredménye.

Gombok: **S1** forrás GRID/SOLAR (coil 0), **S2** fűtés engedélyezés (coil 1), **S3** ciklikus
lekérdezés be/ki, **S4** önteszt, **S5** paritás felismerés, **S8** számlálók törlése.

RGB LED: zöld = jó válasz, piros = hiba, sárga = lekérdezés leállítva, kék = teszt fut.

USB konzol (`h` = súgó): `p` adatok, `t` önteszt, `src g|s`, `heat 0|1`, `poll 0|1`, `i <ms>`,
`id <n>`, `c <baud> <N|E|O>`, `a` paritás felismerés, `to <ms>`, `v 0|1` hex dump, `x`,
nyers kérések: `r <fc> <addr> <n>`, `wc <coil> <0|1>`, `w <reg> <val>`.

> A `w 23 <n>` a slave paritását állítja át (0 = N, 1 = E, 2 = O)! Utána `a`-val újra megtalálható.

## Önteszt (`t` / S4), nem változtat állapotot

1. FC04 input regiszterek, az ID alsó bájtja = slave cím
2. FC01 coil 0..1
3. FC04 a térképen túli cím → 02 kivétel
4. FC01 coil 2 → 02 kivétel
5. FC05 coil 2 → 02 kivétel
6. FC05 coil 0 visszaírása a jelenlegi értékkel
7. FC05 coil 1 visszaírása a jelenlegi értékkel
8. FC03 holding 0
9. Más cím (id+1) nem válaszolhat
10. 50 gyors FC04 egymás után, hiba nélkül

Forrásváltáskor (S1 / `src`) ~3,5 s múlva automatikus ellenőrzés: a status bit1, a visszajelzés
(bit4/bit5) és az eltérés bit (bit6) egyezik-e a kért állással.
