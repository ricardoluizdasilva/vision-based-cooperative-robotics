# Cooperative Navigation with Artificial Intelligence

## Projeto académico

Projeto de Robótica e Visão Computacional desenvolvido
no âmbito do Mestrado em Inteligência Artificial.

## Objetivo

Desenvolver um sistema de navegação autónoma e cooperativa
entre dois robôs móveis heterogéneos, utilizando perceção
visual externa, localização métrica, planeamento de
trajetórias e controlo em malha fechada.

Os robôs deverão aproximar-se dos objetos-alvo sem os
recolher e sem colidir entre si ou com os obstáculos.

## Baseline atual

V406.5 - Automatic Object Approach Planning

Estado: perceção e planeamento implementados.
Execução física da missão cooperativa ainda não autorizada.

## Arquitetura

- Raspberry Pi 5: coordenador central.
- Sony IMX500: aquisição de imagens.
- OpenCV e ArUco: localização visual.
- YOLOv8n: deteção de objetos.
- A*: planeamento de trajetórias.
- Thymio II Wireless: robô móvel ID 0.
- Keyestudio KS0223: robô móvel ID 1.
- Raspberry Pi 4: executor local do Keyestudio.
- Hailo-8: disponível para futura otimização.

## Arena experimental

- Largura: 100 cm.
- Comprimento: 130 cm.
- Altura vertical da câmara: 105 cm.
- Dicionário ArUco: DICT_4X4_50.
- Referências operacionais: IDs 10, 11 e 13.
- Resolução de aquisição: 4056 x 3040.

## Organização do projeto

    calibration/   Calibrações e resultados geométricos
    config/        Configurações do sistema
    docs/          Documentação técnica
    evidencias/    Evidências experimentais
    recursos/      Marcadores e modelos locais
    scripts/       Programas de execução e validação
    src/           Implementação modular
    runtime/       Estado temporário de execução

## Ambientes Python

- Python do sistema: aquisição e localização contínua.
- Conda thymio: geometria e planeamento.
- Conda thymio-yolo: deteção de objetos.

Consultar docs/environment/ para os inventários
dos ambientes utilizados.

## Experiências principais

- EXP14 e EXP15: localização métrica estática.
- EXP16 a EXP18: localização contínua.
- EXP19: planeamento cooperativo.
- EXP20: obstáculos e rejeição de objetivos inseguros.
- EXP21: integração da perceção com o planeamento.
- EXP22 e EXP22B: deteção YOLO.
- EXP23: planeamento automático de aproximação.

## Segurança

Esta baseline não autoriza movimentos físicos.

A navegação permanece condicionada à validação
cinemática, à atualidade da perceção, à integração
dos executores e ao supervisor de segurança.

## Próxima versão

V407.1 - Safety Supervisor

## V407.1 - Central Safety Supervisor

- 31 safety supervisor tests passed.
- 26 simulated executor tests passed.
- 12 coordinator integration tests passed.
- Complete regression: 69/69.
- Live perception integration demonstrated.
- Physical navigation remains disabled.

See [Central Safety Supervisor](docs/14_central_safety_supervisor.md).

Next integration stage: V407.2.

