# V402–V403 — GPIO e interface do KS0223

> Revisão documental de 4/12/2026: secções originais descrevem a V402 histórica; consultar a adenda para o estado posterior V403.

## Âmbito e referência

Mapeamento de trabalho utilizado nos scripts desta conversa, atribuído à documentação do fabricante KS0223. Deve ser confrontado com o esquema e revisão física da placa antes da ligação. Não constitui certificação elétrica. Referências para consulta: https://wiki.keyestudio.com/KS0223_Keyestudio_Smart_Car_Kit_for_Raspberry_Pi e https://docs.keyestudio.com/projects/KS0223/en/latest/ . Não foi efetuada nova verificação independente do esquema nesta consolidação.

| Motor (designação de trabalho) | IN1 BCM (físico) | IN2 BCM (físico) | PWM BCM (físico) |
|---|---|---|---|
| M1 | 22 (15) | 23 (16) | 1 (28) |
| M2 | 20 (38) | 21 (40) | 0 (27) |
| M3 | 24 (18) | 25 (22) | 12 (32) |
| M4 | 26 (37) | 27 (13) | 13 (33) |

A placa foi descrita na análise inicial como tendo dois TB6612. Confirmar fisicamente modelo, polaridade, alimentação, ligação STBY e correspondência dos motores; a atribuição esquerda/direita foi posteriormente confirmada na V403 (ver adenda). GPIO 0/1 são ID_SDA/ID_SCL, normalmente reservados à identificação HAT; os testes sem periféricos demonstraram disponibilidade nesta configuração, não garantem ausência de conflito após montagem.

## Software

`RPi.GPIO` (namespace) → rpi-lgpio 0.6 → lgpio → Linux gpiochip0 → BCM2711. Controlador gpiochip0: 58 linhas; gpiochip1: 8 linhas; gpiochip4 é ligação simbólica para gpiochip0. O utilizador pertence ao grupo gpio e abriu o controlador sem sudo.

| Pacote APT | Versão |
|---|---|
| python3-rpi-lgpio | 0.6-0~rpt1+trixie |
| python3-lgpio | 0.2.2-1~rpt1+trixie |
| python3-gpiozero | 2.0.1-0+rpt1+trixie |
| python3-libgpiod / gpiod | 2.2.1-2+deb13u1 |
| python3-venv | 3.13.5-1 |
| python3-pip | 25.1.1+dfsg-1+rpt1 |

## Testes

`check_gpio.py`: seis imports, 12 atributos GPIO, quatro métodos PWM, permissões e abertura do controlador: PASS. `test_gpio_functional.py`: 12 inicializações LOW, 12 testes HIGH/LOW por leitura da API e quatro canais PWM (100 Hz configurados, duty 0/25/50/75/100/0): PASS, exit 0. A frequência de 100 Hz foi escolhida pelo exemplo executável discutido, apesar de comentário referido de 1000 Hz. Não houve medição independente da forma de onda.

**Apenas com PI4 isolado, sem placa, sensores ou motores:**

```bash
source .venv/bin/activate
python scripts/check_gpio.py
# O próximo teste altera fisicamente os níveis dos GPIO. NÃO executar com periféricos ligados.
python scripts/test_gpio_functional.py
pinctrl get 0-27
gpioinfo -c gpiochip0
```

## Anomalia de cleanup

| BCM | Antes | Após cleanup | Após reboot |
|---|---|---|---|
| 0,1 | input pull-up HIGH | input sem pull HIGH | input pull-up HIGH |
| 12 | input pull-down LOW | input sem pull HIGH | input pull-down LOW |
| 13 | input pull-down LOW | output LOW | input pull-down LOW |
| 20–27 | input pull-down LOW | input sem pull HIGH | input pull-down LOW |

A mensagem de libertação do script não comprovava o estado elétrico final. O reboot recuperou a configuração inicial, mas a causa de GPIO13 permanecer como saída não foi determinada. Entradas sem pull podem flutuar. Não confiar apenas em cleanup nem no watchdog Python para segurança física.

## Requisitos para V403/V404

Inspecionar a placa desligada; verificar tensão de alimentação, polaridade, massa comum, eventual retorno de alimentação para o PI4, nível lógico de 3,3 V (especialmente Echo ultrassónico), STBY e estado durante boot/shutdown/falha do processo. Confirmar pinagem com esquema/revisão física antes de aplicar sinais. Medir PWM independentemente. Só depois testar motores com rodas suspensas, possibilidade de corte físico de alimentação e limites conservadores. A paragem elétrica deve ser garantida independentemente do software e da rede.

Evidências: V402_gpio_check.log, V402_gpio_functional.log, V402_gpio_post_cleanup.log, V402_gpio_post_reboot.log, V402_apt_dependencies.log.

## Adenda V403 — mapeamento físico confirmado (4/12/2026)

| Motor | Posição | IN1 BCM (físico) | IN2 BCM (físico) | PWM BCM (físico) | Invertido |
|---|---|---|---|---|---|
| M1 | Traseira esquerda | 22 (15) | 23 (16) | 1 (28) | Não |
| M2 | Frente esquerda | 20 (38) | 21 (40) | 0 (27) | Sim |
| M3 | Frente direita | 24 (18) | 25 (22) | 12 (32) | Não |
| M4 | Traseira direita | 26 (37) | 27 (13) | 13 (33) | Sim |

As posições foram confirmadas visualmente com rodas suspensas. A inversão é lógica, não uma alteração da cablagem. Para velocidade positiva, M1/M3 usam HIGH/LOW e M2/M4 LOW/HIGH; para velocidade negativa, o inverso. Zero solicita PWM zero e ambos sinais de direção LOW. Frequência configurada 100 Hz, não medida por osciloscópio. Após teste stop e combinado, os 12 GPIO permaneceram OUTPUT LOW; não é garantia após falha/reboot. GPIO0/1 continuam a exigir atenção por serem pinos de identificação HAT.

### Sensores identificados na documentação local do fabricante

Fonte: repositório `KS0223-Keyestudio-Smart-Car-Kit-for-Raspberry-Pi`, ficheiro `3.Raspberry Pi Hardware Control/3.Raspberry Pi Hardware Control.md`, secções 3 e 4. Excerto apresentado em 4/12; não foi verificado o esquema elétrico.

| Componente | BCM | Físico | Estado |
|---|---:|---:|---|
| Ultrassónico TRIG | 14 | 8 | Documentado, não testado |
| Ultrassónico ECHO | 4 | 7 | Documentado, nível lógico não confirmado |
| Servo ultrassónico | 5 | 29 | Documentado, não testado |
| Servo base | 7 | 26 | Documentado, não testado |
| Servo câmara | 6 | 31 | Documentado, não testado |

Não há sobreposição com os pinos dos motores. GPIO14 pode ter funções UART: verificar configuração antes de usar. O GPIO4 deve receber apenas sinal compatível com 3,3 V. Um HC-SR04 convencional alimentado a 5 V pode emitir ECHO a 5 V; a adaptação na placa não está demonstrada. Não ativar o sensor até confirmar o modelo e o circuito de proteção; multímetro convencional não comprova amplitude de impulsos curtos. Não executar exemplos do fabricante com espera ECHO ilimitada ou cleanup global. Os pinos restantes não são automaticamente livres. O modelo do driver, STBY e proteção elétrica continuam por verificar.

