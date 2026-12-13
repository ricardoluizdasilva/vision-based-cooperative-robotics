# Arquitetura do sistema

Raspberry Pi 5 como coordenador central.

A câmara IMX500 fornece imagens externas
utilizadas na localização do robô e dos objetos.

A arquitetura inclui perceção, localização,
planeamento, navegação e controlo.

```mermaid
flowchart TD
    A[IMX500] --> B[ArUco]
    A --> C[YOLO]
    B --> D[Localizacao]
    C --> E[Objetivos]
    D --> F[Planeamento A-star]
    E --> F
    F --> G[Controlo visual]
    G --> H[Executor Thymio]
    H --> A
```

O controlo físico deverá respeitar os
mecanismos de segurança existentes.
