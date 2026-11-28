# NeuroSpine6

Planificació i control d'un braç robòtic de sis eixos per col·locar cargols
pediculars a la columna.

Jordi Puxeu Arbós · Grau en Enginyeria Biomèdica · Universitat de Girona
Tutor: Dr. Josep Forest Collado

Aquest repositori és el codi del Treball Final de Grau. **No és un producte
sanitari i no s'ha d'utilitzar en pacients.**

## Què fa

El programa té tres pantalles, una per etapa:

- **Planificació.** Es veu el TAC en tres talls i en 3D. Cada cargol es dibuixa
  amb dos clics (entrada i punta). Mostra la densitat de l'os on anirà la rosca
  i, a la columna cervical, pot proposar com alinear els cargols per a la
  varilla; el cirurgià accepta o descarta la proposta.
- **Registre.** Ensenya al robot on és cada vèrtebra: es marquen punts al model
  3D, es toquen amb la punta del robot i es calcula la transformació (Kabsch i
  ICP).
- **Robot.** Mostra i mou el braç, virtual o real, amb cinc modes: FK, IK6, IK5,
  mando (el braç copia el controlador mestre) i hand-guide (el braç es mou a mà,
  compensant el pes). A IK5 la broca només avança o retrocedeix per l'eix del
  cargol planificat.

**No cal el robot per provar-lo:** amb `--simulacio` tot funciona amb el robot
virtual.

## Instal·lació

Són quatre passos: instal·lar Python 3.12, baixar el codi, instal·lar les
llibreries i posar les dades del pacient.

| Sistema | Estat |
|---|---|
| macOS (Apple Silicon) | Instal·lació des de zero provada |
| Linux Ubuntu 24.04 (x86 de 64 bits) | Instal·lació des de zero provada |
| macOS (Intel) | Hi ha totes les llibreries; no provat |
| Windows 10 i 11 (64 bits) | Hi ha totes les llibreries; no provat |
| Linux ARM (Raspberry Pi, Jetson) | No funciona: no hi ha PyQt5 per a `pip` |

Cal **Python 3.12 exactament** (amb 3.13 o superior la instal·lació falla), uns
3 GB de disc lliure, 8 GB de RAM i una targeta gràfica amb OpenGL.

### 1. Python 3.12 i git

**macOS** (amb [Homebrew](https://brew.sh)):

```
brew install python@3.12 git
```

**Windows:** instal·la *Python 3.12* (64 bits) des de
[python.org](https://www.python.org/downloads/windows/), marcant **Add python.exe
to PATH**, i [Git](https://git-scm.com/download/win). Si en obrir el programa
falta una DLL, instal·la el
[Visual C++ Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe).

**Linux (Ubuntu 24.04):**

```
sudo apt update
sudo apt install -y git python3 python3-venv libgl1 libegl1 libglib2.0-0 \
  libxkbcommon-x11-0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
  libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 libxcb-xkb1 libxcb-cursor0 \
  libfontconfig1 libdbus-1-3 libnss3 libxcomposite1 libxdamage1 libxrandr2 \
  libxtst6 libxkbfile1 libasound2t64
```

### 2. Baixar el codi

```
git clone https://github.com/Puxeuu/NeuroSpine6.git
cd NeuroSpine6
```

Sense git: al GitHub, botó **Code → Download ZIP**, descomprimeix i obre un
terminal dins la carpeta.

### 3. Instal·lar les llibreries

**macOS i Linux** (a Linux, `python3` en lloc de `python3.12`):

```
python3.12 -m venv venv
venv/bin/python -m pip install --upgrade pip
venv/bin/python -m pip install -r requirements.txt
```

**Windows** (PowerShell o Símbol del sistema):

```
py -3.12 -m venv venv
venv\Scripts\python -m pip install --upgrade pip
venv\Scripts\python -m pip install -r requirements.txt
```

Les versions de `requirements.txt` són les que s'han fet servir; no les canviïs.

### 4. Dades del pacient

El TAC i les malles pesen massa per al repositori. Baixa
`NeuroSpine6_dades_839201.zip` de la pàgina
[Releases](https://github.com/Puxeuu/NeuroSpine6/releases) i descomprimeix-lo
**dins la carpeta del projecte**. Ha de quedar així:

```
NeuroSpine6/
  neurospine.py
  data/pacients/839201/
    escoliosis.nrrd
    medula_rectificada.stl
    vertebres_meshes/
    cargols.json
    registres.json
```

Sense aquestes dades el programa s'obre i la pantalla **Robot** funciona, però
**Planificació** i **Registre** surten amb un error.

## Obrir el programa

| Sistema | Amb robot virtual | Amb el robot real |
|---|---|---|
| macOS i Linux | `venv/bin/python neurospine.py --simulacio` | `venv/bin/python neurospine.py` |
| Windows | `venv\Scripts\python neurospine.py --simulacio` | `venv\Scripts\python neurospine.py` |

La primera vegada que s'obre Planificació triga uns segons (carrega el TAC).
Sense el controlador mestre connectat surt al terminal
`[MandoService] No es pot connectar`: és normal.

Un recorregut típic: a **Planificació**, dibuixar un cargol amb dos clics; a
**Registre**, marcar punts, tocar-los amb el robot i calcular; a **Robot**,
aproximar el braç al cargol (IK6) i avançar per l'eix (IK5).

L'opció `--presentacio` (presentació de la defensa) no funciona amb aquest
repositori perquè els fitxers de la presentació no s'hi inclouen.

## Si alguna cosa falla

| Missatge o símptoma | Solució |
|---|---|
| `No matching distribution found` | No és Python 3.12 de 64 bits. Esborra la carpeta `venv` i repeteix el pas 3 |
| `ModuleNotFoundError` | S'ha obert amb un altre Python: fes servir el de `venv` |
| `Could not load the Qt platform plugin "xcb"` (Linux) | Falta algun paquet del pas 1 |
| Error a Planificació amb `escoliosis.nrrd` | Falten les dades o són en una altra carpeta (pas 4) |
| La vista 3D surt negra o es tanca | Actualitza el controlador de la targeta gràfica; no funciona per escriptori remot sense OpenGL |
| Pip no troba `python3.12` (macOS) | Prova `/opt/homebrew/bin/python3.12` |

## Muntar el robot real

Només per a qui tingui el maquinari. Cada robot necessita el seu calibratge.

### Maquinari

- Sis actuadors SitoDrive (TA-52 a J1–J3, TA-40 a J4–J6) amb identificadors CAN
  de l'1 al 6, i el convertidor USB-CAN del fabricant.
- Font de 24 V i circuit d'aturada d'emergència.
- Un Arduino Ventuno Q (o un altre Linux) que fa de pont entre l'ordinador i els
  motors.
- Opcional: controlador mestre amb un Arduino Mega i sis encoders.

### Programa dels motors (al Ventuno)

Còpia del repositori a `/home/arduino/neurospine6` i, des d'allà:

```
sudo apt install -y git g++
git clone https://github.com/wjwwood/serial.git ~/serial
git -C ~/serial checkout 69e0372cf0d3796e84ce9a09aff1d74496f68720
cd ~/neurospine6/ventuno
g++ -O2 -std=c++17 -pthread motor_daemon.cpp ~/serial/src/serial.cc \
  ~/serial/src/impl/unix.cc ~/serial/src/impl/list_ports/list_ports_linux.cc \
  -I$HOME/serial/include -o motor_daemon
```

Mira el nom del convertidor amb `ls /dev/serial/by-id/`, posa'l a
`motor-daemon.service` (on diu `CANVIA_AIXO`) i instal·la el servei:

```
sudo cp motor-daemon.service mando-bridge.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now motor-daemon
sudo systemctl enable --now mando-bridge   # només amb controlador mestre
journalctl -u motor-daemon -f              # ha de dir «escoltant TCP al port 5000»
```

Si l'usuari del Linux no es diu `arduino`, canvia `User=` i les rutes als dos
fitxers `.service`, i posa l'usuari al grup `dialout`.

El port 5000 no té contrasenya: qui sigui a la mateixa xarxa pot enviar ordres als
motors. Fes servir una xarxa de confiança o un cable directe.

### Controlador mestre

Obre `arduino/mando_encoders/mando_encoders.ino` amb l'Arduino IDE, tria la placa
**Arduino Mega 2560** i puja'l. No necessita cap llibreria. Canals A als pins 2,
3, 21, 20, 19 i 18; canals B als pins 22 a 27.

### Connexió amb l'ordinador

Per defecte el programa busca `ventunoq.local` a la xarxa (ports 5000 i 5001).
Les adreces es canvien a **Ajustos** i s'apliquen en tornar a obrir el programa:

| Connexió | Port del robot | Port del mando |
|---|---|---|
| Xarxa | `tcp://ventunoq.local:5000` | `tcp://ventunoq.local:5001` |
| Cable Ethernet directe (ordinador 10.42.0.1/24, Ventuno 10.42.0.2) | `tcp://10.42.0.2:5000` | `tcp://10.42.0.2:5001` |
| Sense Ventuno, USB a l'ordinador | `COM3`, `/dev/ttyACM0`… | el port de l'Arduino |

La connexió per USB sense Ventuno a macOS no va funcionar bé (massa latència).

### Calibratge

`config/motor_config.yaml` té el zero (`zero_offset_counts`), el sentit i la
reducció de cada motor **d'aquest robot concret**. En un altre robot s'han de
mesurar abans de moure'l.

### Seguretat abans de connectar

1. Aturada d'emergència física a mà i ningú a l'abast del braç.
2. Comprova que **els sis motors** tenen alimentació i bus CAN. Si un no contesta,
   els altres podrien moure's cap a la postura que es veu a la pantalla.
3. Posa el braç a prop de la postura que es veu a la pantalla.
4. Prova primer la comunicació sense el programa:
   `venv/bin/python ventuno/safe_tcp_test.py --host ventunoq.local` (deixa lliure el
   motor 6; no ho
   facis amb el braç carregat).
5. El botó E-STOP del programa no substitueix el físic. En tallar l'alimentació
   el braç pot caure.

## Estructura

| Carpeta | Contingut |
|---|---|
| `neurospine.py` | Punt d'entrada. |
| `config/` | Robot (URDF), mando, col·lisions, motors, eines i models 3D. |
| `data/` | Trajectòria, preferències i una carpeta per pacient. |
| `src/` | Cinemàtica, control, col·lisions, dinàmica, motors i planificació. |
| `scripts/` | L'aplicació: visor del robot, finestra, pantalles i panells. |
| `ventuno/` | El que corre al Ventuno (pont als motors i al mando). |
| `sitodrive/` | Documentació i models dels actuadors (del fabricant). |
| `arduino/` | Programa de l'Arduino del mando. |
| `planols/` | Plànols mecànics en PDF del braç i del controlador mestre. |

Cada fitxer explica al principi, i per blocs, què fa. La guia llarga del codi és
a `LLEGEIXME.txt`.

## Plànols

A [`planols/`](planols/) hi ha els plànols del braç (D.1) i del controlador mestre
(D.2), sense signar. S'han generat amb Claude Code a partir dels models 3D de
SolidWorks i els ha revisat l'autor; abans de fabricar cap peça, comprova les cotes.
Els plànols dels actuadors (D.1.1 i D.1.2) són de SitoDrive.

## Llicència i crèdits

Codi: MIT (vegeu `LICENSE`). El material de SitoDrive (`sitodrive/`,
`ventuno/sitodrive_original/` i els plànols D.1.1 i D.1.2) és del fabricant i no
està cobert per aquesta llicència.

El TAC de les dades és *Scolio* (núm. 58776) d'[embodi3D](https://www.embodi3d.com),
anonimitzat, amb llicència Creative Commons Reconeixement (CC BY). Les malles de la
medul·la i de les vèrtebres s'han segmentat a partir d'aquest volum amb 3D Slicer.
