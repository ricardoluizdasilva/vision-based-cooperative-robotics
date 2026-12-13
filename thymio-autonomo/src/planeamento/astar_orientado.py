"""A* orientado na arena 50x60 cm. Apenas simulação; nunca aciona motores.

Compatível com mapa_arena.py no mesmo diretório (ou em src/planeamento).
"""
import argparse
import heapq
import json
import math
from pathlib import Path
from mapa_arena import MapaArena

# +X (direita), +Y (fundo), -X (esquerda), -Y (frente)
DIRECOES = ((1, 0), (0, 1), (-1, 0), (0, -1))
ANGULOS = (0.0, 90.0, 180.0, -90.0)


def diferenca_angular(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def segmento_seguro(mapa, a, b, passo_cm=0.5):
    """Amostra o segmento; verifica margem e distância a obstáculos circulares."""
    comprimento = math.dist(a, b)
    n = max(1, math.ceil(comprimento / passo_cm))
    for i in range(n + 1):
        t = i / n
        x, y = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
        if not (mapa.margem_cm <= x <= mapa.largura_cm - mapa.margem_cm
                and mapa.margem_cm <= y <= mapa.profundidade_cm - mapa.margem_cm):
            return False
        for ox, oy, raio in mapa.obstaculos:
            if math.hypot(x - ox, y - oy) <= raio + mapa.folga_obstaculos_cm:
                return False
    return True


def astar_orientado(mapa, origem, destino, orientacao_deg, penalizacao_cm=3.0):
    if not mapa.livre(origem) or not mapa.livre(destino):
        raise ValueError('Origem ou destino bloqueado na grelha')
    # Estado (coluna, linha, direção de chegada); -1 = pose inicial real
    inicial = (*origem, -1)
    custos = {inicial: 0.0}
    anteriores = {}
    contador = 0
    def heuristica(c, l):
        return (abs(c - destino[0]) + abs(l - destino[1])) * mapa.celula_cm
    fila = [(heuristica(*origem), 0, inicial)]
    while fila:
        _, _, estado = heapq.heappop(fila)
        c, l, direcao_anterior = estado
        if (c, l) == destino:
            caminho = [estado]
            while caminho[-1] in anteriores:
                caminho.append(anteriores[caminho[-1]])
            return list(reversed(caminho)), custos[estado]
        for d, (dc, dl) in enumerate(DIRECOES):
            proxima = (c + dc, l + dl)
            if not mapa.livre(proxima):
                continue
            if not segmento_seguro(mapa, mapa.centro((c, l)), mapa.centro(proxima)):
                continue
            angulo_previo = orientacao_deg if direcao_anterior == -1 else ANGULOS[direcao_anterior]
            rotacao = abs(diferenca_angular(ANGULOS[d], angulo_previo))
            incremento = mapa.celula_cm + penalizacao_cm * rotacao / 90.0
            novo = (*proxima, d)
            novo_custo = custos[estado] + incremento
            if novo_custo + 1e-9 < custos.get(novo, float('inf')):
                custos[novo] = novo_custo
                anteriores[novo] = estado
                contador += 1
                heapq.heappush(fila, (novo_custo + heuristica(*proxima), contador, novo))
    raise RuntimeError('Sem percurso na grelha com a margem e obstáculos definidos')


def main():
    p = argparse.ArgumentParser(description='Planeamento A* orientado — sem motores')
    p.add_argument('--localizacao-json', type=Path, required=True)
    p.add_argument('--alvo-x', type=float, required=True)
    p.add_argument('--alvo-y', type=float, required=True)
    p.add_argument('--obstaculo', nargs=3, type=float, action='append', metavar=('X','Y','RAIO'))
    p.add_argument('--margem-cm', type=float, default=10.0)
    p.add_argument('--folga-obstaculos-cm', type=float, default=3.0)
    p.add_argument('--penalizacao-rotacao-cm', type=float, default=3.0)
    p.add_argument('--saida', type=Path, default=Path('evidencias/planeamento/teste_astar_orientado.json'))
    args = p.parse_args()
    if args.penalizacao_rotacao_cm < 0:
        p.error('Penalização de rotação não pode ser negativa')
    loc = json.loads(args.localizacao_json.read_text(encoding='utf-8'))
    xy = loc.get('robot_center_xy_cm')
    theta = loc.get('robot_heading_deg')
    if not loc.get('detected') or not isinstance(xy, (list, tuple)) or len(xy) != 2 or theta is None:
        raise ValueError('Localização sem centro e orientação válidos')
    inicio = tuple(map(float, xy))
    theta = float(theta)
    alvo = (args.alvo_x, args.alvo_y)
    mapa = MapaArena(margem_cm=args.margem_cm,
                     obstaculos=tuple(tuple(o) for o in (args.obstaculo or [])),
                     folga_obstaculos_cm=args.folga_obstaculos_cm)
    if not segmento_seguro(mapa, inicio, inicio) or not segmento_seguro(mapa, alvo, alvo):
        raise ValueError('Posição inicial ou alvo real fora da zona segura')
    origem, destino = mapa.celula(*inicio), mapa.celula(*alvo)
    estados, custo = astar_orientado(mapa, origem, destino, theta, args.penalizacao_rotacao_cm)
    centros = [mapa.centro((c, l)) for c, l, _ in estados]
    # Ligação da pose real ao primeiro centro e do último centro ao alvo real.
    # Se insegura, não gerar percurso executável.
    if not segmento_seguro(mapa, inicio, centros[0]):
        raise RuntimeError('Ligação da pose real ao centro da célula inicial não é segura')
    if not segmento_seguro(mapa, centros[-1], alvo):
        raise RuntimeError('Ligação do centro da célula final ao alvo real não é segura')
    pontos = [inicio] + centros + [alvo]
    # Remover apenas duplicados consecutivos, sem atalhos por obstáculos.
    pontos_sem_duplicados = [pontos[0]]
    for pt in pontos[1:]:
        if math.dist(pt, pontos_sem_duplicados[-1]) > 1e-9:
            pontos_sem_duplicados.append(pt)
    comandos = []
    angulo_atual = theta
    distancia_total = 0.0
    for a, b in zip(pontos_sem_duplicados, pontos_sem_duplicados[1:]):
        if not segmento_seguro(mapa, a, b):
            raise RuntimeError(f'Segmento inseguro: {a} -> {b}')
        angulo_destino = math.degrees(math.atan2(b[1]-a[1], b[0]-a[0]))
        rotacao = diferenca_angular(angulo_destino, angulo_atual)
        distancia = math.dist(a, b)
        comandos.append({'destino_cm': list(b), 'rotacao_deg': round(rotacao, 2), 'distancia_cm': round(distancia, 2)})
        distancia_total += distancia
        angulo_atual = angulo_destino
    resultado = {
        'modo': 'simulacao_sem_motores', 'origem_real_cm': list(inicio), 'orientacao_inicial_deg': theta,
        'alvo_real_cm': list(alvo), 'caminho_celulas': [[c, l] for c, l, _ in estados],
        'waypoints_cm': [list(p) for p in pontos_sem_duplicados[1:]], 'comandos': comandos,
        'distancia_total_cm': round(distancia_total, 3), 'custo_astar': round(custo, 3),
        'margem_cm': mapa.margem_cm, 'folga_obstaculos_cm': mapa.folga_obstaculos_cm,
        'obstaculos': [list(o) for o in mapa.obstaculos],
        'aviso': 'Apenas simulação. Sem footprint, dinâmica, localização em tempo real ou garantias antiqueda. NÃO executar nos motores.'
    }
    args.saida.parent.mkdir(parents=True, exist_ok=True)
    args.saida.write_text(json.dumps(resultado, indent=2, ensure_ascii=False), encoding='utf-8')
    print('=== A* ORIENTADO — SIMULAÇÃO SEM MOTORES ===')
    print(f'Origem: {inicio}; orientação: {theta:.2f}°; alvo: {alvo}')
    print(f'Células do caminho: {len(estados)}; custo A*: {custo:.2f}')
    print(f'Distância geométrica: {distancia_total:.2f} cm; comandos: {len(comandos)}')
    for i, comando in enumerate(comandos, 1):
        print(f"{i}. {comando['destino_cm']} | rodar {comando['rotacao_deg']:+.2f}° | avançar {comando['distancia_cm']:.2f} cm")
    print('Relatório:', args.saida)
    print('Nenhum comando enviado aos motores.')


if __name__ == '__main__':
    main()
