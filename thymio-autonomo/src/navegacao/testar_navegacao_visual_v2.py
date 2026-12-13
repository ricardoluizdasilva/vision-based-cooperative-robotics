#!/usr/bin/env python3
"""T06.4A: uma observação visual e decisão simulada; nunca aciona motores."""
import argparse
import json
import math
import subprocess
import sys
from pathlib import Path
from datetime import datetime, timezone

from seguranca_navegacao import verificar_segmento
from modelo_cinematico import planear, TEMPO_IMPULSO_S, VELOCIDADE_LINEAR_CM_S

# CONFIGURAÇÃO EXPERIMENTAL
ROOT = Path(__file__).resolve().parents[2]
LOCALIZADOR = ROOT / 'src/localizacao/localizar_thymio.py'
EVIDENCIAS = ROOT / 'evidencias/navegacao_visual'
TOLERANCIA_DISTANCIA_CM = 3.0
TOLERANCIA_ANGULAR_DEG = 15.0
MARCADOR_CENTRO_CM = -2.8
NORMAL_FRENTE = -1
OFFSET_ANGULAR_DEG = 0.0
RESOLUCAO = (1920, 1080)
TIMEOUT_PROCESSO_S = 60


def normalizar(angulo):
    return (angulo + 180) % 360 - 180


def decidir(pose, alvo, obstaculos=()):
    if pose.get('detected') is not True or pose.get('aruco_id') != 0:
        raise ValueError('ArUco do Thymio não detetado.')
    x, y = map(float, pose['robot_center_xy_cm'])
    theta = float(pose['robot_heading_deg'])
    ax, ay = alvo
    if not all(map(math.isfinite, (x,y,theta,ax,ay))):
        raise ValueError('Coordenadas ou orientação inválidas.')
    d = math.hypot(ax-x, ay-y)
    erro = normalizar(math.degrees(math.atan2(ay-y,ax-x))-theta) if d else 0.0
    r = dict(status='simulation_only', posicao_cm=[x,y], orientacao_deg=theta,
             alvo_cm=list(alvo), distancia_cm=d, erro_angular_deg=erro,
             impulso=None, motores_acionados=False, autorizacao_fisica=False,
             obstaculos=list(obstaculos))
    r['seguranca_inicio'] = verificar_segmento((x,y),(x,y),obstaculos)
    r['seguranca_alvo'] = verificar_segmento(alvo,alvo,obstaculos)
    if not r['seguranca_inicio']['geometria_aceite']:
        r['decisao']='bloqueado_inicio'
    elif not r['seguranca_alvo']['geometria_aceite']:
        r['decisao']='bloqueado_alvo'
    elif d <= TOLERANCIA_DISTANCIA_CM:
        r['decisao']='alvo_dentro_tolerancia'
    else:
        tipo = 'angular' if abs(erro)>TOLERANCIA_ANGULAR_DEG else 'linear'
        plano = planear(tipo, erro if tipo=='angular' else d)
        candidatos = [i for i in plano['impulsos'] if i['validado_duracao']]
        if not candidatos:
            r['decisao']='impulso_residual_nao_validado'
        else:
            impulso = candidatos[0]
            nx, ny = x,y
            if tipo=='linear':
                nx += VELOCIDADE_LINEAR_CM_S*TEMPO_IMPULSO_S*math.cos(math.radians(theta))
                ny += VELOCIDADE_LINEAR_CM_S*TEMPO_IMPULSO_S*math.sin(math.radians(theta))
            r['centro_previsto_cm']=[nx,ny]
            r['seguranca_impulso']=verificar_segmento((x,y),(nx,ny),obstaculos)
            if not r['seguranca_impulso']['geometria_aceite']:
                r['decisao']='bloqueado_impulso'
            else:
                r['decisao']='rodar' if tipo=='angular' else 'avancar'
                r['impulso']=impulso
    return r


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--alvo-x',type=float,required=True)
    p.add_argument('--alvo-y',type=float,required=True)
    p.add_argument('--image',type=Path,help='Imagem existente; omitir para captura nova')
    p.add_argument('--obstaculo',nargs=3,type=float,action='append',default=[])
    a=p.parse_args()
    pasta=EVIDENCIAS/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    pasta.mkdir(parents=True,exist_ok=False)
    imagem=pasta/'arena.jpg'
    saida=pasta/'localizacao.json'
    try:
        if a.image:
            import shutil
            shutil.copyfile(a.image.resolve(),imagem)
        else:
            subprocess.run(['rpicam-still','--nopreview','--width',str(RESOLUCAO[0]),'--height',str(RESOLUCAO[1]),'-o',str(imagem)],check=True,timeout=TIMEOUT_PROCESSO_S)
        subprocess.run([sys.executable,str(LOCALIZADOR),'--image',str(imagem),'--output',str(saida),'--marker-to-center-cm',str(MARCADOR_CENTRO_CM),'--front-normal-sign',str(NORMAL_FRENTE),'--heading-offset-deg',str(OFFSET_ANGULAR_DEG)],check=True,timeout=TIMEOUT_PROCESSO_S)
        pose=json.loads(saida.read_text(encoding='utf-8'))
        resultado=decidir(pose,(a.alvo_x,a.alvo_y),a.obstaculo)
    except (OSError,ValueError,TypeError,KeyError,subprocess.SubprocessError) as exc:
        resultado=dict(status='simulation_only',decisao='bloqueado_erro',erro=str(exc),impulso=None,motores_acionados=False,autorizacao_fisica=False)
    resultado['imagem']=str(imagem)
    resultado['origem_imagem']='existente' if a.image else 'captura_nova'
    relatorio=pasta/'decisao.json'
    relatorio.write_text(json.dumps(resultado,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    print(json.dumps(resultado,indent=2,ensure_ascii=False))
    print('Relatório:',relatorio)
    return 1 if resultado['decisao']=='bloqueado_erro' else 0


if __name__=='__main__':
    sys.exit(main())
