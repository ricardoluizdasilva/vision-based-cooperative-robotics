# Segurança e limitações conhecidas

## Estado da baseline

V406.5 - Planeamento experimental.

NAVIGATION AUTHORIZED: FALSE

## Localização visual

- A perda de referências fixas invalida a localização.
- A EXP18 apresentou 110 frames inválidos por referências
  insuficientes.
- A frequência de processamento observada situa-se
  aproximadamente entre 3 e 4.4 FPS.
- A idade efetiva das imagens do sensor ainda deverá
  ser validada para o controlo físico.

## Geometria

- A calibração extrínseca convencional apresentou
  discrepâncias relativamente à altura física.
- A localização estática foi avaliada num número
  limitado de posições.
- Foram observadas discrepâncias na reconstrução
  da dimensão do marcador do Keyestudio.

## Cinemática

- Os desvios angulares encontram-se provisoriamente
  estimados.
- A validação angular em várias orientações está pendente.
- Os desfasamentos entre os centros dos marcadores
  e os centros cinemáticos ainda não estão medidos.

## Deteção de objetos

- A lata foi classificada como bottle.
- Foi observado um falso positivo sobre um robô.
- A chávena originou deteções duplicadas.
- As coordenadas resultam de uma aproximação geométrica.
- A localização física dos objetos está por validar.

## Planeamento

- Os raios de segurança constituem aproximações
  experimentais.
- A ausência de colisões foi avaliada no modelo.
- Os objetos são considerados estacionários.
- O planeamento sequencial pressupõe a chegada
  do primeiro robô ao seu objetivo.
- A trajetória deverá ser revalidada antes da execução.

## Requisitos para autorizar movimentos

1. Supervisor de segurança implementado.
2. Comunicação validada com os dois executores.
3. Paragem em caso de perda de localização.
4. Paragem em caso de estado desatualizado.
5. Watchdog independente do ciclo de perceção.
6. Validação dos centros cinemáticos.
7. Validação da orientação dos robôs.
8. Confirmação das coordenadas dos objetos.
9. Movimentos limitados e supervisionados.
10. Replaneamento a partir das posições reais.
11. Verificação da paragem efetiva dos motores.

A validação computacional não constitui uma certificação
de segurança física.
