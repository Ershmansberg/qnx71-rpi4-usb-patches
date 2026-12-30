# QNX 7.1 Raspberry Pi 4 USB xHCI / VL805 Patches

Patch and bring-up helpers for using the stock QNX Neutrino 7.1 USB stack
(`devu-hcd-xhci.so` + `io-usb-otg`) with the BCM2711 PCIe root complex and
VL805 xHCI controller on Raspberry Pi 4 (`aarch64le`).

No QNX SDK binaries, third-party SDK sources, firmware or keys are included.
The binary patch operates on a local copy of the stock QNX 7.1 file and
verifies all expected instruction words before modifying anything.

## Contents

- `patches/patch-xhci71.py` — binary patch for stock QNX 7.1
  `devu-hcd-xhci.so`: replaces six 64-bit MMIO stores (`str x`) to xHCI
  operational/runtime registers with pairs of 32-bit stores (low, then high),
  using code stubs in the unused `xhci_dump_regs()` area at `0x6938..0x69fc`.
  Patched sites:
  - `0x59e0` — `do_cmd` CRCR abort write (also reads ring paddr from the
    controller object instead of CRCR MMIO);
  - `0x5c04` — `cmdring_create` CRCR;
  - `0x82e0` — `evtring_create` ERDP;
  - `0x8380` — `evtring_create` ERSTBA;
  - `0x8ad0` — `evt_handler` ERDP;
  - `0xee90` — `xhci_controller_start` DCBAAP.
- `src/pcie-vl805.c` — BCM2711 PCIe root complex + VL805 bring-up utility:
  root complex init and link training, outbound window CPU `0x600000000` →
  PCI `0xf8000000` (64 MB), inbound RAM window PCI 0 → CPU 0 (4 GB, DMA
  address == CPU physical address), root bridge setup, VL805 BAR0/command
  programming, and VideoCore mailbox tag `0x00030058`/`0x00100000` firmware
  reset when config `0x50` is zero.
- `scripts/usb_start.sh` — QNX 7.1 startup script:
  `pcie-vl805 -v`,
  `io-usb-otg -d xhci ioport=0x600000000,irq=175,iosize=0x10000`,
  `waitfor`, `usb`.
- `LICENSE`.

QNX 7.1 `io-usb-otg` already supports `iosize=0x10000`, so no patch for
`io-usb-otg` is required (unlike QNX 7.0).

## Why the patch is needed

On BCM2711/VL805, 64-bit xHCI registers (`ERSTBA`, `ERDP`, `CRCR`, `DCBAAP`)
must be written as two separate 32-bit stores (low dword, then high dword);
a 64-bit `str x` reaches only the low dword. The stock QNX 7.1 xHCI HCD uses
`str x` for these registers, so the event ring and command ring do not work
(`Enable Slot` times out). `patch-xhci71.py` replaces each store with a
short stub that emits the low and high 32-bit writes and then branches back.

## Usage

Run from the repository root (paths below are examples; use your own QNX 7.1
target path):

```powershell
python patches\patch-xhci71.py <qnx710>\target\qnx7\aarch64le\lib\dll\devu-hcd-xhci.so out\devu-hcd-xhci.so
```

Place the patched `devu-hcd-xhci.so` in the IFS instead of the stock one.

Build `pcie-vl805` with the QNX 7.1 target headers:

```powershell
aarch64-unknown-nto-qnx7.1.0-gcc -std=gnu99 -O2 -D_QNX_SOURCE ^
    -isystem <qnx710>\target\qnx7\usr\include ^
    -static-libgcc -Wl,-dynamic-linker,/usr/lib/ldqnx-64.so.2 ^
    src\pcie-vl805.c -o pcie-vl805
```

Start USB on the board (after boot/SSH):

```sh
ksh /proc/boot/usb_start.sh < /dev/null > /tmp/usb_start.log 2>&1
tail -20 /tmp/usb_start.log
/sbin/usb
```

Expected result: `/sbin/pcie-vl805 -v` brings up PCIe/VL805; `io-usb-otg`
starts with `ioport=0x600000000,irq=175,iosize=0x10000`; `usb` shows the hub
and connected devices.

## Notes

- `patch-xhci71.py` assumes the exact stock QNX 7.1 binary layout and aborts
  if any expected word differs; it also checks the code cave bounds.
- Do not run `pcie-vl805` on a live system with an already active USB stack:
  re-initializing the root complex while xHCI is running can hang the PCIe
  bus (run it once at boot before `io-usb-otg`).
- `usb_start.sh` uses `/sbin/...` paths for the IFS layout of the reference
  QNX 7.1 image; adjust paths if your image places utilities elsewhere.

## Verified on hardware

On Raspberry Pi 4 with QNX Neutrino 7.1 (`aarch64le`):
- patched `devu-hcd-xhci.so` + stock `io-usb-otg` + `pcie-vl805` start VL805 xHCI;
- `usb` enumerates the USB2 hub `2109:3431` and four keys `1bc0:0055`;
- USB client test suite passes (4 devices detected, HID ALL OK, direct/API
  tests rc=0, probe OK, D2C rc=0).

## License

Apache License 2.0 (`LICENSE`).

---

# QNX 7.1 Raspberry Pi 4: патч USB xHCI / VL805

Патч и утилиты для работы штатного USB-стека QNX Neutrino 7.1
(`devu-hcd-xhci.so` + `io-usb-otg`) с PCIe root complex BCM2711 и xHCI VL805
на Raspberry Pi 4 (`aarch64le`).

Бинарники QNX SDK, исходники сторонних SDK, прошивки и ключи в репозиторий не
входят. Бинарный патч работает с локальной копией штатного файла QNX 7.1 и
проверяет все ожидаемые слова инструкций до изменений.

## Состав

- `patches/patch-xhci71.py` — патч штатного `devu-hcd-xhci.so` QNX 7.1:
  заменяет шесть 64-битных MMIO store (`str x`) в operational/runtime
  регистры xHCI на пары 32-битных store (сначала low, затем high); заглушки
  размещаются в неиспользуемом коде `xhci_dump_regs()` по адресу
  `0x6938..0x69fc`. Патчатся:
  - `0x59e0` — запись CRCR в `do_cmd` (abort; адрес кольца берётся из
    объекта контроллера, а не из CRCR MMIO);
  - `0x5c04` — CRCR в `cmdring_create`;
  - `0x82e0` — ERDP в `evtring_create`;
  - `0x8380` — ERSTBA в `evtring_create`;
  - `0x8ad0` — ERDP в `evt_handler`;
  - `0xee90` — DCBAAP в `xhci_controller_start`.
- `src/pcie-vl805.c` — утилита инициализации BCM2711 PCIe RC + VL805:
  инициализация RC и тренировка линка, outbound окно CPU `0x600000000` →
  PCI `0xf8000000` (64 МБ), inbound RAM окно PCI 0 → CPU 0 (4 ГБ, DMA-адрес
  равен физическому), настройка root bridge, BAR0/command VL805 и сброс
  прошивки через VideoCore mailbox (`tag 0x00030058`, value `0x00100000`)
  при `config 0x50 == 0`.
- `scripts/usb_start.sh` — скрипт запуска на QNX 7.1:
  `pcie-vl805 -v`,
  `io-usb-otg -d xhci ioport=0x600000000,irq=175,iosize=0x10000`,
  `waitfor`, `usb`.
- `LICENSE`.

В QNX 7.1 `io-usb-otg` уже поддерживает `iosize=0x10000`, поэтому патч для
`io-usb-otg` не требуется (в отличие от QNX 7.0).

## Зачем нужен патч

На BCM2711/VL805 64-битные регистры xHCI (`ERSTBA`, `ERDP`, `CRCR`, `DCBAAP`)
нужно писать двумя отдельными 32-битными записями (сначала low, затем high);
64-битный `str x` доносит только младшие 32 бита. Штатный xHCI HCD QNX 7.1
использует `str x`, поэтому event ring и command ring не работают
(`Enable Slot` завершается таймаутом). `patch-xhci71.py` заменяет каждую
запись на короткую заглушку, выполняющую два 32-битных store и возврат.

## Использование

Из корня репозитория (пути ниже — пример, используйте свой путь к target QNX 7.1):

```powershell
python patches\patch-xhci71.py <qnx710>\target\qnx7\aarch64le\lib\dll\devu-hcd-xhci.so out\devu-hcd-xhci.so
```

Положить пропатченный `devu-hcd-xhci.so` в IFS вместо штатного.

Сборка `pcie-vl805` с заголовками таргета QNX 7.1:

```powershell
aarch64-unknown-nto-qnx7.1.0-gcc -std=gnu99 -O2 -D_QNX_SOURCE ^
    -isystem <qnx710>\target\qnx7\usr\include ^
    -static-libgcc -Wl,-dynamic-linker,/usr/lib/ldqnx-64.so.2 ^
    src\pcie-vl805.c -o pcie-vl805
```

Запуск USB на плате (после загрузки/SSH):

```sh
ksh /proc/boot/usb_start.sh < /dev/null > /tmp/usb_start.log 2>&1
tail -20 /tmp/usb_start.log
/sbin/usb
```

Ожидаемый результат: `/sbin/pcie-vl805 -v` поднимает PCIe/VL805;
`io-usb-otg` стартует с `ioport=0x600000000,irq=175,iosize=0x10000`; `usb`
показывает хаб и подключённые устройства.

## Примечания

- `patch-xhci71.py` рассчитан на точную раскладку штатного бинарника QNX 7.1
  и аварийно завершается при несовпадении ожидаемых слов; также проверяется
  размер code cave.
- Не запускайте `pcie-vl805` на живой системе с уже работающим USB-стеком:
  повторная инициализация root complex при активном xHCI может подвесить
  PCIe-шину (запускать один раз при загрузке до `io-usb-otg`).
- `usb_start.sh` использует пути `/sbin/...` для раскладки эталонного образа
  QNX 7.1; при другой раскладке поправьте пути.

## Проверено на железе

На Raspberry Pi 4 под QNX Neutrino 7.1 (`aarch64le`):
- пропатченный `devu-hcd-xhci.so` + штатный `io-usb-otg` + `pcie-vl805`
  запускают xHCI VL805;
- `usb` перечисляет USB2-хаб `2109:3431` и 4 ключа `1bc0:0055`;
- USB-тесты проходят (4 устройства, HID ALL OK, direct/API rc=0, probe OK,
  D2C rc=0).

## Лицензия

Apache License 2.0 (`LICENSE`).
