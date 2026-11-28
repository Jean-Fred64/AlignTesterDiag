# Liaison Pauline DE10-Nano ↔ AlignTesterDiag

Ce document décrit l'architecture complète à 3 couches permettant de piloter un lecteur de disquettes connecté à une carte **Terasic DE10-Nano (Pauline Rev_A)** depuis **AlignTesterDiag** via Ethernet UDP, en cohabitation transparente avec le démon officiel Pauline (`/usr/sbin/pauline`) et avec le backend USB **Greaseweazle V4 / V4.1**.

---

## 1. Architecture complète à 3 couches

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│  Couche 3 : Client Rust — AlignTesterDiag (--pauline <IP[:PORT]>)            │
│  Windows / Linux / macOS • TUI 60 Hz • DPLL 72 MHz • WPC • Gap 4b • FAT12   │
│  src/backend/pauline.rs  <──>  Trait FloppyHardwareBackend  <──>  gw.rs     │
└──────────────────────────────────┬───────────────────────────────────────────┘
                                   │ Ethernet UDP :9000 (Magic 0x504C4E01)
                                   │ Flux 50 MHz compact + LZ4 + CRC-32 IEEE
┌──────────────────────────────────▼───────────────────────────────────────────┐
│  Couche 2 : Démon ARM — /home/pauline/pauline_udp (--coexist par défaut)     │
│  Pauline_UDP_Standalone/main_udp.c + lz4.c (binaire ARM statique)            │
│  Auto-arbitrage avec /usr/sbin/pauline • /dev/mem (0xFF200000 & 0x20000000)  │
└──────────────────────────────────┬───────────────────────────────────────────┘
                                   │ Bus HPS-to-FPGA (Avalon-MM) + DDR3 DMA ch4
┌──────────────────────────────────▼───────────────────────────────────────────┐
│  Couche 1 : FPGA Cyclone V — soc_system.rbf personnalisé (Rev_A)             │
│  floppy_interface.vhd • floppy_dma_master.vhd • floppy_dumper.vhd            │
│  Capture 50 MHz • Écriture DDR3 directe • Sécurité WPT/WGATE • Bus 34 pins   │
└──────────────────────────────────────────────────────────────────────────────┘
```

---

### 1.1 Couche FPGA (`.rbf` personnalisé)

Le bitstream personnalisé est compilé depuis le dépôt `Pauline_FDC-main` (`FPGA_Pauline/Rev_A/`, Cyclone V `5CSEBA6U23I7`) avec les adaptations suivantes dans le cœur `pauline_core` :

- **Capture de flux 50 MHz (`floppy_dumper.vhd`)** :
  - Échantillonnage natif à **50 MHz** (`sample_rate_divisor = 0`, soit 20 ns/tick) : 16 ticks par mot 32 bits en DDR3 (`12 500 octets/ms`).
  - Les 16 bits bas (`15..0`, MSB-first) portent les transitions de `FLOPPY_I_DATA` (`fast_capture_sig`) et le bit 16 porte `FLOPPY_I_INDEX`.
  - Filtres anti-glitch matériels configurés à 80 ns (`4 ticks @ 50 MHz`) et impulsion `STEP` de 8 µs (`400 ticks @ 50 MHz`).
- **Écriture directe depuis la DDR3 (`floppy_dma_master.vhd`, `floppy_dumper.vhd`, `floppy_interface.vhd`)** :
  - Activation sécurisée par double verrouillage dans `ctrl_control_reg` (`0x8C`) : `ctrl_enable_write <= ctrl_control_reg(25) and ctrl_control_reg(21) and (not ctrl_control_reg(20))`.
  - Signal `dumper_write_mode` transmis à `floppy_dma_master` (canal DMA 4) : en mode écriture, le maître Avalon-MM lit la mémoire DDR3 (`0x20000000`, fenêtre 32 Mo) vers `pop_fifo` (4096 mots = 16 384 octets) au lieu d'injecter des zéros.
  - Protection matérielle `write_protect <= floppy_i_wpt` câblée directement dans `floppy_dumper.vhd` : interdit matériellement toute assertion de `floppy_write_gate` (`WGATE`) ou `floppy_data_wr` (`WDATA`) sur disquette protégée.
  - Arrêt propre de l'écriture sur `write_done` (`out_status_q2(0) = '1'`), sur timeout index ou sur désarmement logiciel (coupure immédiate de `WGATE` sur second front `INDEX` lors d'une écriture `terminate_at_index`).
- **Pilotage bas niveau des lignes lecteur (`0xFF200000`)** :
  - Sélection lecteur `SEL0..3` (bits `0..3`), `MOTOR` (bit `4`), `SIDE1` (bit `5`), capteurs `TRK00` (bit `6`), `WPT` (bit `8`) et `INDEX` (bit `9`).
  - Support natif du câblage **IBM PC croisé** (`Drive 0 / A:` -> `SEL2` + `SEL0`, `Drive 1 / B:` -> `SEL1` + `MOTOR`) et du bus **Shugart droit** (`DS0..DS3` + `MOTOR`).
  - Déplacement pas-à-pas via `floppy_ctrl_headmove` (`0x94`).
- **Déploiement sur la DE10-Nano** :
  - Le bitstream compilé est converti en Raw Binary File et copié sous le nom `soc_system.rbf` sur la partition de boot FAT (`/mnt/boot` ou partition 1 de la carte microSD), chargé automatiquement par U-Boot au démarrage.

---

### 1.2 Couche Démon ARM (`Pauline_UDP_Standalone/pauline_udp`)

Le démon embarqué (`Pauline_UDP_Standalone/main_udp.c` + `lz4.c` / `lz4.h`) assure le pont temps réel entre Ethernet UDP et les registres FPGA/DDR3 :

- **Protocole binaire UDP (port `9000`, Little-Endian)** :
  - En-tête de requête (7 octets) : `magic = 0x504C4E01` (`"PLN\x01"`), `seq` (`u16`), `opcode` (`u8`).
  - Opcodes supportés :
    - `0x01` `CMD_LOCK_HW` / `0x02` `CMD_UNLOCK_HW` (`CMD_DISCONNECT`)
    - `0x10` `CMD_SELECT_DRIVE` (drive, side, bus_mode, step_delay_us)
    - `0x11` `CMD_MOTOR` (ON / OFF avec désélection explicite pour éteindre la LED lecteur)
    - `0x12` `CMD_RECALIBRATE` / `0x13` `CMD_SEEK` / `0x14` `CMD_READ_TRK00`
    - `0x15` `CMD_GET_STATUS` / `0x16` `CMD_PANIC_RESET`
    - `0x20` `CMD_READ_FLUX` (capture 50 MHz -> flux compact -> LZ4 -> chunks UDP 1360 o + CRC-32 IEEE)
    - `0x22` `CMD_WRITE_FLUX_CHUNK` (réassemblage jusqu'à 512 chunks × 1200 o, vérification CRC-32 IEEE)
    - `0x21` `CMD_WRITE_FLUX` (décompression LZ4 -> rendu bitmap 50 MHz en DDR3 avec +1024 o de padding neutre `0x00000000` -> DMA écriture ou DC Erase `WRITE_FLAG_DC_ERASE`, cache idempotent par `session_id`).
- **Compression LZ4 & encodage flux 50 MHz** :
  - Encodage compact avant LZ4 : `1..249` = delta direct 1 octet, `0xFA` = delta `u16`, `0xFB` = delta `u32`, `0xFC` = timestamp `INDEX` (`u32`), `0x00` = fin de flux.
- **Cross-compilation statique ARM** :
  ```bash
  cd Pauline_UDP_Standalone
  arm-linux-gnueabihf-gcc -O2 -Wall -Wextra -static main_udp.c lz4.c -o pauline_udp -lpthread
  ```
  Le drapeau `-static` produit un exécutable autonome (~513 Ko) compatible à la fois avec les rootfs `armel` et `armhf` de la DE10-Nano sans dépendance de `libc` partagée.

---

### 1.3 Couche Client Rust (`AlignTesterDiag --pauline <IP>`)

- **Multiplateforme & abstraction matérielle** :
  - Compilable et exécutable sur **Windows, Linux et macOS** (`aligntester-diag --pauline 192.168.1.28` ou `--pauline=192.168.1.28:9000`).
  - Le trait `FloppyHardwareBackend` (`src/backend/mod.rs`) fait cohabiter sans friction le backend **Greaseweazle V4 / V4.1 USB** (`src/backend/gw.rs`) et le backend **Pauline UDP** (`src/backend/pauline.rs`).
  - Conversion temporelle `50 MHz ↔ 72 MHz` par accumulation entière 64 bits (`decode_pauline_flux_stream` et `encode_pauline_write_flux_stream`) garantissant **zéro dérive cumulée** sur toute la révolution.
  - Délai de pas mécanique adaptatif selon le profil (`pauline_step_delay_for_profile`) : **3 ms** (3.5" & 5.25" HD), **6 ms** (5.25" DD), **12 ms** (3" Amstrad CPC).
- **Synthèse MFM, WPC symétrique et Gap 4b (`src/hw/format.rs`)** :
  - **Précompensation d'écriture symétrique (`WPC`)** sur les pistes internes (`cyl >= 40`) : décalage de `±125 ns` (`9 ticks @ 72 MHz`, soit `6 ticks = 120 ns @ 50 MHz`) calculé par deltas signés sur les intervalles non modifiés (`2T` adjacent à `>= 3T`), assurant une symétrie parfaite (`3T-2T-3T` / `2T-3T-2T`) sans dérive de phase.
  - **Remplissage `Gap 4b` (`0x4E`)** calibré pour tenir proprement dans une révolution avec **≥ 1.5 ms de marge** avant l'impulsion `INDEX` suivante :
    - 300 RPM : `198 500` bits MFM en HD (1.44M) et `99 250` bits MFM en DD (720K / 360K / Atari / CPC) → `198.5 ms`.
    - 360 RPM : `165 000` bits MFM en 5.25" HD (1.2M) et `99 000` bits MFM en 5.25" DD sur lecteur HD → `165.0 ms`.
- **Vérification rapide *Read-After-Write*** :
  - Relecture immédiate sur 1 révolution après écriture (activable par <kbd>V</kbd> dans la fenêtre Format), validant 100 % des secteurs attendus, 0 erreur CRC et une qualité DPLL `Q >= 85 %` (jusqu'à 2 tentatives automatiques en cas d'anomalie).
- **Boot sector FAT12 MS-DOS authentique (`src/hw/fs.rs`)** :
  - Génération d'un secteur de boot MS-DOS 5.0/6.22 (`OEM = "MSDOS5.0"`, BPB complet, FAT1 & FAT2 initialisées avec le Media Descriptor approprié, répertoire racine propre, signature `0x55AA`).
  - Injection d'un **stub x86 16 bits mode réel** à l'offset `0x3E` affichant `"Non-System disk or disk error / Replace and press any key when ready"` via `INT 10h` / `INT 16h` / `INT 19h`, assurant une compatibilité complète avec **Norton Disk Doctor (`NDD`)** et **MS-DOS `CHKDSK`**.

---

## 2. Mode d'auto-arbitrage `--coexist` et démarrage automatique

### 2.1 Principe de cohabitation sur une seule DE10-Nano

Pour éviter tout conflit d'accès concurrent aux registres FPGA (`0xFF200000`) et à la mémoire DMA DDR3 (`0x20000000`) entre `pauline_udp` et le démon officiel Pauline (`/usr/sbin/pauline`), `pauline_udp` fonctionne par défaut en mode **`--coexist`** :

1. **Veille passive au démarrage** : `pauline_udp` ouvre uniquement son socket UDP `:9000` sans ouvrir `/dev/mem` et sans toucher au démon officiel `/usr/sbin/pauline` (l'interface web et les captures officielles restent 100 % opérationnelles).
2. **Acquisition matérielle quasi instantanée** : dès réception d'un paquet UDP valide `AlignTesterDiag` (`magic = 0x504C4E01` et opcode connu, hors `CMD_DISCONNECT` redondant), `pauline_udp` :
   - arrête proprement `/usr/sbin/pauline` (`killall pauline`, attente jusqu'à 2 s via `pidof pauline`, repli `killall -9 pauline` si nécessaire),
   - ouvre `/dev/mem` (`O_RDWR | O_SYNC`), mappe les registres FPGA et la fenêtre DDR3 32 Mo, puis initialise les multiplexeurs et filtres anti-glitch.
3. **Restitution automatique du démon officiel** :
   - déclenchée **immédiatement** à la fermeture propre d'`AlignTesterDiag` (touche <kbd>Q</kbd> / <kbd>X</kbd> / `Ctrl+C` → envoi de `CMD_UNLOCK_HW` / `CMD_DISCONNECT`),
   - ou **automatiquement après 30 secondes d'inactivité UDP** (`COEXIST_IDLE_TIMEOUT_MS = 30000`), par exemple en cas de coupure réseau ou de crash client.
   - `pauline_udp` exécute `hw_panic_reset()`, libère les `mmap` et ferme `/dev/mem`, puis relance automatiquement :
     ```sh
     /usr/sbin/pauline -home_folder:/home/pauline/Disks_Captures -server >/dev/null 2>&1 &
     ```
   - Le serveur Web / WebSocket officiel Pauline redevient pleinement disponible sous **~10 secondes** (temps de rechargement de `libhxcfe.so`).

> [!NOTE]
> Pour un banc de test dédié sans démon officiel, l'option `--exclusive` (ou `--no-coexist`) acquiert immédiatement le FPGA au démarrage sans gérer `/usr/sbin/pauline`.

### 2.2 Options CLI de `pauline_udp`

```text
Usage: pauline_udp [--coexist | --exclusive] [-p|--port PORT] [PORT]
  --coexist    Veille passive ; auto-arbitrage FPGA avec /usr/sbin/pauline (défaut)
  --exclusive  Acquisition FPGA immédiate au démarrage sans gérer /usr/sbin/pauline
  -p, --port   Port d'écoute UDP (défaut : 9000)
```

### 2.3 Installation sur la DE10-Nano et démarrage SysVinit

1. **Copier le binaire ARM statique** sur la DE10-Nano (ex. `192.168.1.28`) :
   ```bash
   scp Pauline_UDP_Standalone/pauline_udp root@192.168.1.28:/home/pauline/pauline_udp
   ssh root@192.168.1.28 "chmod +x /home/pauline/pauline_udp"
   ```

2. **Créer le script de démarrage SysVinit `/etc/rcS.d/S98_pauline_udp.sh`** :
   ```sh
   #!/bin/sh
   # Démarre le pont UDP AlignTesterDiag en mode veille passive (--coexist)
   /home/pauline/pauline_udp --coexist >> /var/log/pauline_udp.log 2>&1 &
   ```
   Puis le rendre exécutable :
   ```bash
   ssh root@192.168.1.28 "chmod +x /etc/rcS.d/S98_pauline_udp.sh"
   ```

3. **Vérifier les logs et le fonctionnement** :
   ```bash
   # Sur la DE10-Nano :
   tail -f /var/log/pauline_udp.log

   # Depuis le PC (Windows / Linux / macOS) :
   aligntester-diag --pauline 192.168.1.28 --drive 0
   ```
