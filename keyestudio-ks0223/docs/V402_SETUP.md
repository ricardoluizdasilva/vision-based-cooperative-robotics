# V402 — Configuração do Raspberry Pi 4

> Revisão documental de 4/12/2026: secções originais descrevem a V402 histórica; consultar a adenda para o estado posterior V403.

**Projeto:** Robótica e Visão — Mestrado em Inteligência Artificial  
**Data das evidências:** 1 de dezembro de 2026  
**Âmbito:** infraestrutura do Keyestudio KS0223, sem integração elétrica dos motores.

## 1. Objetivo e arquitetura

O PI5 coordena a perceção global (Sony IMX500, OpenCV, ArUco, YOLOv8n) e o planeamento A*. O PI4 será o executor local do Keyestudio (ArUco ID 1). O Thymio 2 Wireless (ID 0) mantém a baseline V308. A navegação cooperativa destina-se a alcançar objetos, não a recolhê-los. Nesta fase apenas se validaram infraestrutura e protótipos de diagnóstico; a integração com V308 não foi realizada.

## 2. Inventário validado

| Item | Valor |
|---|---|
| PI4 | Model B Rev 1.4, 8 GB RAM (7,6 GiB visíveis) |
| Armazenamento | microSD 32 GB nominal |
| SO | Raspberry Pi OS Lite ARM64, Debian 13.8 Trixie |
| Kernel inicial / final | 6.18.60 / 6.18.65+rpt-rpi-v8 |
| Python | 3.13.5 |
| Host PI4 | madrlspi4robot, 192.168.1.184 |
| Host PI5 | madrlspiaiwk, 192.168.1.129 |
| Utilizador | madrlds |
| Rede | 192.168.1.0/24, gateway 192.168.1.254, DHCP |
| Fuso | Europe/Lisbon, NTP sincronizado |
| Projeto | ~/projetos/robotica/keyestudio |
| Git | 2.47.3 |
| Ruff | 0.17.6 |

## 3. Instalação do SO

No Windows, utilizar Raspberry Pi Imager, selecionar Raspberry Pi 4 e Raspberry Pi OS Lite (64-bit), Trixie. Selecionar exclusivamente o cartão de 32 GB (a gravação apaga o cartão). Personalizar hostname, utilizador, Wi-Fi, país PT, timezone e SSH. Não registar palavras-passe na documentação. Arrancar o PI4 separado da placa de expansão, alimentado por USB-C.

```powershell
ssh madrlds@192.168.1.184
```

No PI4:

```bash
cat /proc/device-tree/model; echo
free -h
cat /etc/os-release
uname -m; uname -r
lsblk; df -h /
hostnamectl; ip -br addr
python3 --version
vcgencmd measure_temp
vcgencmd get_throttled
timedatectl
ip route
ping -c 4 1.1.1.1
getent hosts www.raspberrypi.com
sudo apt update
apt list --upgradable
sudo apt full-upgrade
sudo reboot
```

Após o reinício: kernel 6.18.65, 57,9 °C (47,2 °C antes da atualização), throttled=0x0, 23 GiB disponíveis, SSH ativo e enabled, zero serviços falhados, nenhuma atualização pendente. EEPROM e VL805 reportaram up to date. Não utilizar `rpi-update` nesta baseline.

## 4. Python e dependências

```bash
sudo apt install python3-venv python3-pip
mkdir -p ~/projetos/robotica/keyestudio
cd ~/projetos/robotica/keyestudio
mkdir -p config docs scripts tests src/{hardware,communication,control} evidencias/{capturas,logs,videos}
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
cat .venv/pyvenv.cfg
python -m pip list --local
python scripts/check_python.py
```

O ambiente virtual usa Python nativo e permite importar bibliotecas APT. Não é isolamento completo. O teste Python passou nos 12 imports e no relógio monotónico (0,500 s). O pip 25.1.1 e Ruff 0.17.6 estão instalados localmente. Não usar `sudo pip` nem `--break-system-packages`.

## 5. GPIO e resolução de incidente

A imagem já incluía `python3-rpi-lgpio` 0.6. A instalação de `python3-rpi.gpio` removeu esse pacote; foi também detetada uma cópia local de RPi.GPIO 0.7.1 na venv. Ambas as implementações usam o namespace `RPi.GPIO`. A correção consistiu em remover a cópia local e o pacote original e reinstalar a camada de compatibilidade APT.

```bash
# Apenas se o conflito voltar a ocorrer; confirmar Location antes de remover.
python -m pip show RPi.GPIO
python -m pip uninstall RPi.GPIO  # apenas se estiver dentro da .venv
deactivate
sudo apt remove python3-rpi.gpio
sudo apt install python3-rpi-lgpio
source .venv/bin/activate
apt-cache policy python3-rpi.gpio python3-rpi-lgpio
python -m pip list --local
python scripts/check_gpio.py
```

O módulo final foi importado de `/usr/lib/python3/dist-packages/RPi/GPIO/__init__.py`. O acesso sem sudo e os testes funcionais sem periféricos passaram. Consultar GPIO_MAPPING.md para a anomalia após cleanup e as restrições de segurança.

## 6. Git e desenvolvimento remoto

```bash
sudo apt install git openssh-client curl wget tree ca-certificates
git config --global user.name "Ricardo Luiz da Silva"
# Configurar user.email localmente com o endereço escolhido.
git config --global init.defaultBranch main
git config --global core.autocrlf input
git config --global core.editor nano
ssh-keygen -t ed25519 -C "madrlspi4robot-github"
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519
cat ~/.ssh/id_ed25519.pub
```

Não substituir chaves existentes. Adicionar apenas a chave pública ao GitHub, verificar a fingerprint do servidor pela documentação oficial e testar `ssh -T git@github.com`. A autenticação foi confirmada. A chave privada nunca deve ser copiada para o repositório.

No Windows, adicionar a chave pública do cliente a `~/.ssh/authorized_keys` do PI4 e configurar `%USERPROFILE%\.ssh\config` (sem extensão):

```ssh-config
Host madrlspi4robot
    HostName 192.168.1.184
    User madrlds
    IdentityFile ~/.ssh/id_ed25519
    IdentitiesOnly yes
    ServerAliveInterval 30
    ServerAliveCountMax 3
```

O incidente SSH usava o utilizador Windows `ricar` em vez de `madrlds`. Validar a configuração efetiva com `ssh -G madrlspi4robot` e testar a ligação. O utilizador confirmou a resolução. No VS Code, ligar via Remote SSH, abrir a pasta do projeto, instalar Python/Pylance/Ruff no host remoto e selecionar `.venv/bin/python`. Os diagnósticos Python e GPIO passaram no ambiente remoto.

```bash
python -m pip install ruff==0.17.6
ruff check .
ruff format --check .
python -m pip freeze --local > requirements-dev.txt
```

O Ruff detetou F541 (f-string sem interpolação) e I001 (imports); foram propostas correções automáticas. A última execução reportou All checks passed. O projeto usa `pyproject.toml` com target py313, line-length 88, regras E/F/I/W. Excluir .venv, caches, .lgd-nfy*, credenciais e vídeos grandes do Git. Rever logs antes de versionar.

O repositório local foi inicializado em main. Remote: `git@github.com:ricardoluizdasilva/keyestudio-ks0223.git`. O primeiro push falhou com Repository not found; o utilizador confirmou resolução após instruções de criação/verificação do remoto. Hash e visibilidade efetiva não foram apresentados.

## 7. Rede e comunicação

PI4 e PI5 na mesma sub-rede, Wi-Fi 5 GHz canal 52, BSSID distintos. O PI4 tinha sinal -59 dBm e o PI5 -67 dBm na baseline. A experiência EXP-02 desligou apenas o power save do PI4:

```bash
sudo iw dev wlan0 set power_save off
iw dev wlan0 get power_save
```

Para persistência (procedimento proposto; execução e reboot não confirmados):

```bash
WIFI_PROFILE="$(nmcli -g GENERAL.CONNECTION device show wlan0)"
nmcli -g 802-11-wireless.powersave connection show "$WIFI_PROFILE"
sudo nmcli connection modify "$WIFI_PROFILE" 802-11-wireless.powersave 2
```

Guardar valor anterior para reversão. Após reinício verificar `iw dev wlan0 get power_save` e o perfil. O estado atual OFF foi confirmado, mas não há evidência inequívoca de persistência após reboot. Recomenda-se reserva DHCP para PI4; não confirmada.

A comunicação TCP/NDJSON foi validada com cliente temporário no PI5 e servidor diagnóstico no PI4. Não foram efetuadas alterações de configuração ou código V308 nos procedimentos relatados. Ver COMMUNICATION_PROTOCOL.md e V402_VALIDATION_REPORT.md.

## 8. Estrutura e encerramento

Scripts confirmados: check_python.py, check_gpio.py, test_gpio_functional.py, test_tcp_server.py, test_watchdog_simulation.py. Logs em evidencias/logs. Resultados de clientes temporários foram apresentados no chat; nem todos têm ficheiro local confirmado. Os documentos desta entrega consolidam os resultados, não substituem os logs originais.

Antes de fechar: verificar persistência Wi-Fi, rever alterações e logs, executar Ruff e diagnósticos não atuantes, guardar documentação, commit/push e tag anotada V402. Não repetir testes atuantes com a placa montada.

## 9. Limitações e transição

A V402 não valida alimentação da placa, pinagem física, sinais PWM medidos, comportamento STBY, sensores, motores ou paragem elétrica. O watchdog é uma máquina de estados testada com relógio simulado; não foi integrado no servidor nem num supervisor real. Próxima fase proposta V403: inspeção física e elétrica antes de energizar a placa; posteriormente controlo, calibração, ArUco ID 1, navegação e cooperação. A ventoinha original deve ser ligada apenas após confirmar tensão, conector e espaço.

## 10. Adenda de atualização — 4 de dezembro de 2026 (V403)

As secções anteriores descrevem a infraestrutura histórica V402. O commit `8cc5761` corresponde à inicialização e `6ed2272` à consolidação KRCP/watchdog. A tag anotada V402 aponta para `6ed2272` e foi publicada no GitHub. A diretoria docs estava vazia no momento da publicação; esta documentação é retrospetiva e não altera essa tag. Branch atual: `feature/v403-hardware-integration`. A visibilidade do remoto não foi confirmada.

### Recuperação e persistência da rede

Após perda de Wi-Fi/SSH e aviso de subtensão, o perfil NetworkManager não foi encontrado numa tentativa de ativação. Foi recriado com `sudo nmcli --ask dev wifi connect "<SSID>"`. Não está provado que a subtensão tenha causado a perda do perfil. Configuração verificada em 4/12:

```bash
PROFILE="$(nmcli -g GENERAL.CONNECTION device show wlan0)"
sudo nmcli connection modify "$PROFILE" \
  connection.autoconnect yes connection.autoconnect-retries 0 \
  connection.autoconnect-priority 100 connection.permissions "" \
  802-11-wireless.powersave 2 ipv4.method auto
sudo systemctl enable NetworkManager ssh
```

Perfil persistente em `/etc/NetworkManager/system-connections/`, root:root, modo 600. Reinício por software validado às 20:05:29: IPv4 192.168.1.184, Wi-Fi conectado, -49 dBm, 433,3 Mbit/s RX/TX (taxas de ligação, não throughput), 5260 MHz, power save OFF, ambos serviços active/enabled, zero unidades falhadas, 35,5 °C, throttled=0x0. Após testes integrados: -53 dBm, ligação mantida. A reserva DHCP, backup seguro do perfil e cold boot não foram confirmados.

Backup recomendado (contém segredos; nunca versionar):
```bash
sudo install -d -m 700 /root/backups/networkmanager
sudo cp -a /etc/NetworkManager/system-connections "/root/backups/networkmanager/$(date +%Y%m%d-%H%M%S)"
```

Para cold boot supervisionado: rodas suspensas, motores parados, `sudo poweroff`, aguardar encerramento completo, desligar fisicamente e voltar a ligar; verificar SSH, perfil, IP, power save e throttling. Manter alimentação USB-C separada da alimentação da placa enquanto não for confirmada a proteção contra retorno de corrente. Não repetir testes GPIO atuantes V402 com a expansão montada.

### Situação atual

A integração dos quatro motores foi efetuada na V403; ver V403_HARDWARE_INTEGRATION.md e V403_VALIDATION_REPORT.md. A V308 e o PI5 permanecem inalterados nos procedimentos relatados. Não há validação de autonomia física, watchdog real, sensor ultrassónico ou alimentação em movimento no chão.

