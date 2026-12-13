# Deteção e localização de objetos

## Modelo

YOLOv8n reutilizado da baseline Thymio V308.

Inferência no CPU do Raspberry Pi 5.

## Configuração experimental

- Imagem original: 4056 x 3040.
- Resolução de inferência: 2048.
- Confiança mínima: 0.15.

## Resultados EXP22B

| Classe | Confianca | Interpretacao |
|---|---:|---|
| cell phone | 0.508 | Falso positivo Thymio |
| bottle | 0.399 | Lata |
| cup | 0.229 | Chavena |
| bowl | 0.160 | Duplicacao da chavena |

## Localização métrica

O ponto inferior central da bounding box
aproxima o contacto do objeto com a arena.

A distorção é corrigida antes da aplicação
da homografia.

## Coordenadas calculadas

| Objeto | X cm | Y cm |
|---|---:|---:|
| Lata | 91.441 | 91.746 |
| Chavena | 25.951 | 38.286 |

A associação foi confirmada visualmente.

A precisão métrica está por validar.

## Programa

scripts/localizar_objetos_v406.py

## Evidências

evidencias/objetos/

## Pesos

Consultar docs/models/README.md.

Os pesos encontram-se preservados localmente
e no backup integral, com manifesto SHA-256.
