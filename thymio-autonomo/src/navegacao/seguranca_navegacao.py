#!/usr/bin/env python3
"""Filtro geométrico experimental. Não autoriza movimento físico."""
import argparse
import json
import math

LARGURA_ARENA_CM = 50.0
COMPRIMENTO_ARENA_CM = 60.0
LARGURA_ROBOT_CM = 11.0
CENTRO_FRENTE_CM = 7.8
CENTRO_TRASEIRA_CM = 2.8
RAIO_ENVOLVENTE_CM = 10.0
MARGEM_ADICIONAL_CM = 5.0  # hipótese, não limite de erro validado


def verificar_segmento(inicio, fim, obstaculos=()):
    x, y = map(float, inicio)
    u, v = map(float, fim)
    if not all(map(math.isfinite, (x,y,u,v))):
        raise ValueError('Coordenadas não finitas')
    raio = RAIO_ENVOLVENTE_CM + MARGEM_ADICIONAL_CM
    motivos = []
    for nome, a, b in [('inicio',x,y), ('fim',u,v)]:
        if not (raio <= a <= LARGURA_ARENA_CM-raio and raio <= b <= COMPRIMENTO_ARENA_CM-raio):
            motivos.append(f'{nome}: envolvente fora da zona permitida')
    dx, dy = u-x, v-y
    for ox, oy, r in obstaculos:
        if not all(map(math.isfinite,(ox,oy,r))) or r < 0:
            raise ValueError('Obstáculo inválido')
        t = max(0.,min(1.,((ox-x)*dx+(oy-y)*dy)/(dx*dx+dy*dy))) if dx or dy else 0.
        if math.hypot(x+t*dx-ox,y+t*dy-oy) <= raio+r:
            motivos.append('Interseção com obstáculo circular')
    return dict(status='simulation_only', geometria_aceite=not motivos, autorizacao_fisica=False, raio_total_cm=raio, motivos=motivos, aviso='Margem hipotética; não garante segurança física nem deteção de obstáculos.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--inicio',nargs=2,type=float,required=True)
    p.add_argument('--fim',nargs=2,type=float,required=True)
    p.add_argument('--obstaculo',nargs=3,type=float,action='append',default=[])
    a=p.parse_args()
    print(json.dumps(verificar_segmento(a.inicio,a.fim,a.obstaculo),ensure_ascii=False,indent=2))




def verificar_pose_varrida(inicio, heading, comando, distancia, obstaculos):
    """Filtro experimental: margem original + deriva e discretizacao hipoteticas."""
    x,y=map(float,inicio)
    if not all(map(math.isfinite,(x,y,heading,distancia))) or distancia < 0:
        raise ValueError('Pose invalida')
    if comando not in ('TURN_LEFT','TURN_RIGHT','MOVE_FORWARD','STOP'):
        raise ValueError('Comando invalido')
    # Rotacao observada ~17 graus; intervalo experimental ampliado ate 30.
    giro = {'TURN_LEFT':30.,'TURN_RIGHT':-30.}.get(comando,0.)
    margem = MARGEM_ADICIONAL_CM + 0.5
    # Incerteza angular hipotetica de +/- 5 graus; amostragem de 1 grau.
    motivos=[]
    for ox,oy,r in obstaculos:
        if not all(map(math.isfinite,(ox,oy,r))) or r<0: raise ValueError('Obstaculo invalido')
    n=max(1,math.ceil(abs(giro)),math.ceil(distancia/0.25))
    for i in range(n+1):
        t=i/n
        for erro in range(-5,6):
            a=math.radians(heading+giro*t+erro)
            b=math.radians(heading+erro)
            cx=x+distancia*t*math.cos(b); cy=y+distancia*t*math.sin(b)
            c,s=math.cos(a),math.sin(a)
            for f,l in ((7.8,5.5),(7.8,-5.5),(-3.,5.5),(-3.,-5.5)):
                px=cx+f*c-l*s; py=cy+f*s+l*c
                if not (margem<=px<=50-margem and margem<=py<=60-margem):
                    motivos.append('Envolvente orientada fora da margem')
            for ox,oy,r in obstaculos:
                dx,dy=ox-cx,oy-cy
                f=dx*c+dy*s; l=-dx*s+dy*c
                d=math.hypot(max(-3.-f,0.,f-7.8),max(abs(l)-5.5,0.))
                # Preservar tambem a exclusao circular original dos objetos.
                if d<=r+margem or math.hypot(dx,dy)<=r+15.:
                    motivos.append('Intersecao com zona de exclusao de objeto')
    return dict(status='simulation_only', geometria_aceite=not motivos, autorizacao_fisica=False, motivos=sorted(set(motivos)), margem_cm=margem, giro_maximo_hipotetico_deg=abs(giro), aviso='Modelo experimental; deriva e erros nao limitados por validacao independente.')

if __name__=='__main__':
    main()
