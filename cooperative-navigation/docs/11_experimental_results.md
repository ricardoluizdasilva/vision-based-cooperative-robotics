# Resultados experimentais

Baseline V406.5
Data de consolidação: 2026-12-06

## Calibração intrínseca

Resolução: 4056 x 3040.

Modelo selecionado: D_standard.

- Imagens de treino: 26.
- Imagens de validação utilizadas na seleção: 4.
- Erro médio quadrático de treino: 1.4813 px.
- Erro de validação: 3.9872 px.

A validação utilizada na seleção do modelo não constitui
uma avaliação final independente.

## Calibração extrínseca

A estimativa extrínseca convencional não atingiu a
consistência pretendida com a geometria física.

Altura física da câmara: 105 cm.
Altura estimada pelo modelo D_standard de 16 pontos:
96.0038 cm.

RMSE de reprojeção: aproximadamente 25.99 px.

A localização operacional utiliza uma abordagem
geométrica com homografia e compensação de altura.

## EXP13 - Repetibilidade ArUco

- Capturas: 10.
- Deteção simultânea dos robôs: 10/10.
- Deteções totais de marcadores: 57/60.
- Foram observadas perdas de referências fixas.

## EXP14 e EXP15 - Localização estática

| Experiência | Robô | Erro cm |
|---|---|---:|
| EXP14 | Thymio | 0.098 |
| EXP14 | Keyestudio | 0.589 |
| EXP15 | Thymio | 0.116 |
| EXP15 | Keyestudio | 0.211 |

Erro médio nas quatro observações: aproximadamente
0.253 cm.

Os resultados não representam uma validação integral
de toda a superfície da arena.

## EXP16 - Localização contínua

- Frames: 100.
- Frames válidos: 99.
- Frames inválidos: 1.
- Frequência média: 3.89 FPS.
- Ciclo médio: 256.53 ms.

A utilização das quatro referências apresentou
inconsistências geométricas relativamente à solução
com três referências.

## EXP17 - Homografia estabilizada

- Frames: 110.
- Inicialização: 9 frames.
- Frames válidos: 101.
- Frequência média: 3.35 FPS.
- Ciclo médio: 297.7 ms.

Desvio padrão da posição estática:

| Robô | X cm | Y cm |
|---|---:|---:|
| Thymio | 0.00278 | 0.00324 |
| Keyestudio | 0.00313 | 0.00457 |

Estabilidade temporal não equivale a exatidão métrica.

## EXP18 - Movimento manual

- Frames totais: 300.
- Frames válidos: 181.
- Inicialização: 9.
- Referências insuficientes: 110.
- Disponibilidade: 60.33%.
- Frequência média: 4.37 FPS.

Foram observadas recuperações automáticas da localização.

A disponibilidade durante movimentos permanece uma
limitação operacional.

## EXP19 - Planeamento cooperativo

Resultado: PASS para ambos os robôs em simulação.

## EXP20 - Obstáculos

- EXP20A: desvio de obstáculo - PASS.
- EXP20B: prevenção de colisão entre robôs - PASS.
- EXP20C: rejeição de objetivo inseguro - PASS.

Resultados exclusivamente relativos ao modelo
de planeamento.

## EXP21 - Planeamento com perceção real

| Indicador | Execução 1 | Execução 2 |
|---|---:|---:|
| Idade do estado publicado ms | 64.51 | 260.24 |
| Trajetória Thymio cm | 17.799 | 17.800 |
| Trajetória Keyestudio cm | 26.640 | 26.638 |
| Planeamento total ms | 12.864 | 10.038 |

Resultado: PASS nas duas execuções.

A idade do estado publicado não é equivalente à idade
efetiva da imagem adquirida pelo sensor.

## EXP22 e EXP22B - YOLO

| Indicador | EXP22 | EXP22B |
|---|---:|---:|
| Resolução | 1280 | 2048 |
| Confiança mínima | 0.25 | 0.15 |
| Deteções | 0 | 4 |
| Candidatos | 0 | 2 |
| Tempo ms | 2975.86 | 5308.98 |

Validação visual EXP22B:

- bottle: lata de Coca-Cola, confiança 0.399.
- cup: chávena, confiança 0.229.
- bowl: deteção duplicada da chávena.
- cell phone: falso positivo sobre o Thymio.

A localização métrica dos objetos utiliza o centro
inferior da bounding box como aproximação.

## EXP23 - Planeamento automático de aproximação

| Indicador | Thymio | Keyestudio |
|---|---:|---:|
| Candidatos | 36 | 36 |
| Válidos | 17 | 15 |
| Rejeitados | 19 | 21 |
| Aproximação cm | 18.308 | 27.965 |
| Trajetória cm | 24.075 | 14.838 |
| Orientação final graus | 60 | 250 |
| Tempo de planeamento ms | 143.807 | 91.083 |

Tempo total de planeamento: 234.890 ms.

Distância total planeada: 38.913 cm.

Resultado: PASS_PLANNING.

Não foram executados movimentos físicos nesta experiência.

## Conclusão

A baseline V406.5 demonstra a integração da perceção,
localização, deteção de objetos e planeamento cooperativo.

A validação física integral da navegação autónoma dos
dois robôs permanece pendente.
