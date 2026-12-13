# Localização contínua

## Programas

- scripts/localizacao_continua_v405.py
- scripts/localizacao_estavel_v405.py
- scripts/localizacao_cinematica_v405.py

## Aquisição

Picamera2, resolução 4056 x 3040.

## Homografia estabilizada

A homografia é inicializada através de
dez observações válidas das referências.

Referências operacionais: 10, 11 e 13.

A transformação permanece fixa durante
a sessão, com monitorização das referências.

## Publicação

runtime/robot_poses.json

A publicação é atómica.

O estado inclui identificadores de sessão,
frame, coordenadas, orientação, timestamps
e indicadores de validade.

## Evidências

evidencias/localizacao/continuous/

## Resultados

| Experiencia | Frames validos | FPS |
|---|---:|---:|
| EXP16 | 99/100 | 3.89 |
| EXP17 | 101/110 | 3.35 |
| EXP18 | 181/300 | 4.37 |

Na EXP18 ocorreram 110 invalidações devido
a referências insuficientes.

## Segurança

Estados inválidos não autorizam movimentos.

A idade do estado publicado não substitui
a validação da idade da imagem do sensor.

O sistema ainda não constitui um controlador
de tempo real com garantias determinísticas.
