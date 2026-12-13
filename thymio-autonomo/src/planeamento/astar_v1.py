"""Planeamento A* de quatro direções, sem controlo de motores."""
import argparse
import heapq
import json
from pathlib import Path
from mapa_arena import MapaArena


def astar(mapa, origem, destino):
    if not mapa.livre(origem): raise ValueError(f'Origem bloqueada/insegura: {origem}')
    if not mapa.livre(destino): raise ValueError(f'Destino bloqueado/inseguro: {destino}')
    def h(p): return abs(p[0]-destino[0])+abs(p[1]-destino[1])
    fila = [(h(origem), 0, origem)]
    custos = {origem: 0}
    anteriores = {}
    while fila:
        _, custo, atual = heapq.heappop(fila)
        if custo != custos.get(atual): continue
        if atual == destino:
            percurso = [atual]
            while atual in anteriores:
                atual = anteriores[atual]
                percurso.append(atual)
            return list(reversed(percurso))
        for prox in mapa.vizinhos(atual):
            novo = custo + 1
            if novo < custos.get(prox, float('inf')):
                custos[prox] = novo
                anteriores[prox] = atual
                heapq.heappush(fila, (novo+h(prox), novo, prox))
    raise RuntimeError('Sem percurso seguro na grelha')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--localizacao-json', type=Path)
    p.add_argument('--inicio-x', type=float, default=24.921)
    p.add_argument('--inicio-y', type=float, default=34.645)
    p.add_argument('--alvo-x', type=float, default=35.0)
    p.add_argument('--alvo-y', type=float, default=45.0)
    p.add_argument('--margem-cm', type=float, default=10.0)
    p.add_argument('--obstaculo', type=float, nargs=3, action='append', metavar=('X','Y','RAIO'))
    p.add_argument('--saida', type=Path, default=Path('evidencias/planeamento/teste_astar.json'))
    args = p.parse_args()
    if args.localizacao_json:
        with args.localizacao_json.open(encoding='utf-8') as f: loc = json.load(f)
        xy = loc.get('robot_center_xy_cm')
        if not loc.get('detected') or not isinstance(xy, list) or len(xy) != 2:
            raise ValueError('Localização sem centro válido')
        x, y = map(float, xy)
    else: x, y = args.inicio_x, args.inicio_y
    mapa = MapaArena(margem_cm=args.margem_cm, obstaculos=tuple(tuple(o) for o in (args.obstaculo or [])))
    origem, destino = mapa.celula(x,y), mapa.celula(args.alvo_x,args.alvo_y)
    caminho = astar(mapa, origem, destino)
    pontos = [list(mapa.centro(c)) for c in caminho]
    resultado = {'modo':'simulacao_sem_motores','origem_real_cm':[x,y], 'alvo_real_cm':[args.alvo_x,args.alvo_y], 'origem_celula':list(origem), 'destino_celula':list(destino), 'caminho_celulas':[list(c) for c in caminho], 'waypoints_cm':pontos, 'comprimento_aproximado_cm':(len(caminho)-1)*mapa.celula_cm, 'margem_cm':mapa.margem_cm, 'obstaculos':list(mapa.obstaculos), 'aviso':'Grelha de pontos, não verifica colisões ao longo de segmentos contínuos; não usar diretamente para comandar motores.'}
    args.saida.parent.mkdir(parents=True,exist_ok=True)
    args.saida.write_text(json.dumps(resultado,ensure_ascii=False,indent=2),encoding='utf-8')
    print('=== TESTE A* — SEM MOTORES ===')
    print(f'Arena: {mapa.colunas} colunas x {mapa.linhas} linhas, célula {mapa.celula_cm:g} cm')
    print(f'Origem: ({x:.3f}, {y:.3f}) cm -> célula {origem}')
    print(f'Alvo: ({args.alvo_x:.3f}, {args.alvo_y:.3f}) cm -> célula {destino}')
    print(f'Passos: {len(caminho)-1}; comprimento aproximado: {resultado["comprimento_aproximado_cm"]:.1f} cm')
    print('Waypoints (cm):',pontos)
    print('Relatório:',args.saida)

if __name__ == '__main__': main()
