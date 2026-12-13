# Arquitetura do sistema

## Objetivo

Navegação autónoma e cooperativa de dois robôs
móveis heterogéneos até objetos-alvo.

## Componentes

| Componente | Responsabilidade |
|---|---|
| Raspberry Pi 5 | Coordenador central |
| Sony IMX500 | Aquisição de imagens |
| OpenCV ArUco | Localização visual |
| YOLOv8n | Deteção semântica de objetos |
| A* | Planeamento de trajetórias |
| Thymio II Wireless | Plataforma móvel ID 0 |
| Raspberry Pi 4 | Executor local Keyestudio |
| Keyestudio KS0223 | Plataforma móvel ID 1 |
| Hailo-8 | Aceleração futura |

## Arquitetura lógica

```mermaid
flowchart TD
    A[IMX500] --> B[ArUco]
    A --> C[YOLO]
    B --> D[Localizacao metrica]
    C --> D
    D --> E[Mapa de ocupacao]
    E --> F[A*]
    F --> G[Coordenador de missao]
    G --> H[Supervisor de seguranca]
    H --> I[Thymio]
    H --> J[Keyestudio]
    I --> A
    J --> A
```

## Estado de implementação

A perceção e o planeamento estão implementados.

O supervisor de segurança, a integração dos
executores e a missão cooperativa física são
componentes previstos para V407 e V408.

## Comunicação

O Thymio utiliza comunicação wireless através
da infraestrutura existente da V308.

O Keyestudio utiliza um executor local no Pi 4,
com comunicação remota validada na V404.

## Separação de responsabilidades

A aquisição contínua utiliza o Python do sistema.

O processamento geométrico e o planeamento
utilizam o ambiente Conda thymio.

A deteção YOLO utiliza o ambiente thymio-yolo.

Apenas um processo deverá controlar a câmara
em cada momento.
