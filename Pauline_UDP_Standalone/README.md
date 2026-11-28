# Pauline_UDP_Standalone

Démon ARM bas niveau exposant un pont Ethernet UDP (port `9000`, magic `0x504C4E01`) entre la carte **DE10-Nano Pauline** et **AlignTesterDiag**.

## Compilation croisée ARM statique

```bash
arm-linux-gnueabihf-gcc -O2 -Wall -Wextra -static main_udp.c lz4.c fb0_ui.c -o pauline_udp -lpthread
```

> Le binaire statique fonctionne indifféremment sur un rootfs `armel` ou `armhf` sans dépendance dynamique.

## Déploiement sur la DE10-Nano

```bash
scp pauline_udp root@192.168.1.28:/home/pauline/pauline_udp
ssh root@192.168.1.28 "chmod +x /home/pauline/pauline_udp"
```

### Démarrage automatique (SysVinit)

Créer `/etc/rcS.d/S98_pauline_udp.sh` (`chmod +x`) :

```sh
#!/bin/sh
/home/pauline/pauline_udp --coexist >> /var/log/pauline_udp.log 2>&1 &
```

- En mode `--coexist` (défaut), le démon reste en veille passive et laisse `/usr/sbin/pauline` actif jusqu'à l'arrivée d'un paquet valide `AlignTesterDiag`.
- À la sortie (`Q` / `CMD_DISCONNECT`) ou après **30 s d'inactivité UDP**, le FPGA est libéré et `/usr/sbin/pauline -home_folder:/home/pauline/Disks_Captures -server` est automatiquement relancé (interface web/websocket de nouveau prête sous ~10 s après rechargement de `libhxcfe.so`).

Pour l'architecture complète à 3 couches (FPGA `.rbf`, protocole UDP/LZ4, client Rust), voir [../docs/PAULINE.md](../docs/PAULINE.md).
