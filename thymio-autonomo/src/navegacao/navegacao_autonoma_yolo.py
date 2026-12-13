"""
Navegacao autonoma do Thymio com ArUco e YOLO.

Versao 1:
- Captura automatica da arena.
- Localizacao do Thymio.
- Detecao e localizacao do objeto.
- Decisao de movimento.
- Verificacao geometrica.
- Simulacao sem acionamento dos motores.
"""

import json
import math
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np


# =========================================================
# CONFIGURACAO
# =========================================================

ROOT = Path(__file__).resolve().parents[2]

sys.path.insert(0, str(ROOT / "src"))

from percecao.calibrar_arena_aruco import (
    carregar_configuracao,
    detetar_marcadores,
    calcular_homografia
)

from navegacao.navegar_ate_objeto import decidir

from navegacao.seguranca_navegacao import (
    verificar_pose_varrida
)

CONFIG_PATH = ROOT / "config/arena/arena_95cm.json"

EVIDENCIAS = ROOT / "evidencias/navegacao_autonoma"

LOCALIZADOR = (
    ROOT / "src/localizacao/localizar_thymio_horizontal.py"
)

DETECTOR = (
    ROOT / "src/percecao/detetar_objetos_yolo.py"
)

MODEL_PATH = ROOT / "modelos/yolo/yolov8n.pt"

YOLO_ENV = "thymio-yolo"

CAMERA_WIDTH = 4056
CAMERA_HEIGHT = 3040

CAMERA_X_CM = 25.0
CAMERA_Y_CM = -60.0

HEADING_OFFSET_DEG = 0.0

YOLO_IMAGE_SIZE = 1600

TARGET_CLASS = "chavena_01"
MIN_CONFIDENCE = 0.25

# Parametros experimentais.
TARGET_RADIUS_CM = 5.0
MAX_MARKER_RMSE_CM = 0.8

CAPTURE_TIMEOUT_MS = 1000
PROCESS_TIMEOUT_S = 120


# Caracterizacao experimental V200

LINEAR_SPEED_MEASURED_CM_S = 12.0

LINEAR_DISPLACEMENT_MAX_OBSERVED_CM = 6.0

LINEAR_PREDICTION_SAFETY_FACTOR = 1.25

LINEAR_SPEED_PREDICTION_CM_S = (
    LINEAR_SPEED_MEASURED_CM_S
    * LINEAR_PREDICTION_SAFETY_FACTOR
)

# =========================================================
# FUNCOES AUXILIARES
# =========================================================

def executar(comando):

    print("\nExecutando:")
    print(" ".join(map(str, comando)))

    subprocess.run(
        list(map(str, comando)),
        cwd=ROOT,
        check=True,
        timeout=PROCESS_TIMEOUT_S
    )


def carregar_json(path):

    with open(path, encoding="utf-8") as f:
        return json.load(f)


def guardar_json(path, dados):

    with open(path, "w", encoding="utf-8") as f:
        json.dump(
            dados,
            f,
            indent=4,
            ensure_ascii=False
        )


def criar_sessao():

    timestamp = datetime.now(
        timezone.utc
    ).strftime("%Y%m%dT%H%M%S_%fZ")

    pasta = EVIDENCIAS / timestamp

    pasta.mkdir(
        parents=True,
        exist_ok=False
    )

    return pasta


# =========================================================
# CAPTURA DA ARENA
# =========================================================

def capturar_imagem(pasta):

    imagem = pasta / "arena.jpg"

    executar([
        "rpicam-still",
        "--nopreview",
        "--timeout", CAPTURE_TIMEOUT_MS,
        "--width", CAMERA_WIDTH,
        "--height", CAMERA_HEIGHT,
        "--mode", f"{CAMERA_WIDTH}:{CAMERA_HEIGHT}",
        "-o", imagem
    ])

    if not imagem.is_file():
        raise RuntimeError("Captura indisponivel.")

    return imagem


# =========================================================
# LOCALIZACAO DO THYMIO
# =========================================================

def localizar_thymio(imagem, pasta):

    output = pasta / "thymio"

    executar([
        sys.executable,
        LOCALIZADOR,
        "--image", imagem,
        "--config", CONFIG_PATH,
        "--camera-x", CAMERA_X_CM,
        "--camera-y", CAMERA_Y_CM,
        "--heading-offset", HEADING_OFFSET_DEG,
        "--output-dir", output
    ])

    robot = carregar_json(
        output / "thymio_localizacao.json"
    )

    if not robot["detected"]:
        raise RuntimeError("Thymio nao detetado.")

    if not robot["robot_center_inside_arena"]:
        raise RuntimeError("Thymio fora da arena.")

    rmse = robot["marker_dimension_rmse_cm"]

    if (
        not math.isfinite(rmse)
        or rmse > MAX_MARKER_RMSE_CM
    ):
        raise RuntimeError(
            f"Geometria do marcador invalida: {rmse}"
        )

    return robot


# =========================================================
# DETECAO YOLO
# =========================================================

def detetar_objeto(imagem, pasta, target=TARGET_CLASS):

    catalogo, classes = carregar_identidades()
    if target not in catalogo:
        raise ValueError("Alvo inativo ou desconhecido")
    aliases = [c for c, ident in classes.items() if ident == target]
    output = pasta / "yolo"
    frame = cv2.imread(str(imagem))
    if frame is None: raise RuntimeError("Imagem invalida")
    markers, _, _, _ = detetar_marcadores(frame)
    pts = np.array([markers[i]["centro"] for i in (10,11,12,13)])
    lo,hi = pts.min(axis=0),pts.max(axis=0)
    # Recorte sem deformar objetos elevados; margem ampla acima da arena.
    w,h = frame.shape[1],frame.shape[0]
    roi = [max(0,int(lo[0]-0.15*(hi[0]-lo[0]))),max(0,int(lo[1]-0.65*(hi[1]-lo[1]))),min(w,int(hi[0]+0.15*(hi[0]-lo[0]))+1),min(h,int(hi[1]+0.15*(hi[1]-lo[1]))+1)]

    executar([
        "conda", "run",
        "--no-capture-output",
        "-n", YOLO_ENV,
        "python",
        DETECTOR,
        "--image", imagem,
        "--model", MODEL_PATH,
        "--imgsz", YOLO_IMAGE_SIZE,
        "--output-dir", output, "--target", aliases[0], "--target-classes", *aliases, "--roi", *roi
    ])

    return carregar_json(
        output / "objetos_detetados.json"
    )


# =========================================================
# LOCALIZACAO DO OBJETO NA ARENA
# =========================================================

def carregar_identidades():
    dados = carregar_json(ROOT / "config/objetos/objetos_alvo.json")
    catalogo, classes, ids = {}, {}, set()
    for item in dados["objetos"]:
        ident = item["id"]
        if not isinstance(ident, str) or not ident or ident in ids:
            raise ValueError("Identificador invalido ou duplicado")
        ids.add(ident)
        if not item["ativo"]:
            continue
        raio = float(item["radius_cm"])
        aliases = item["yolo_classes"]
        if not isinstance(aliases, list) or not aliases or not math.isfinite(raio) or not 0 < raio <= 7:
            raise ValueError("Catalogo invalido")
        for classe in aliases:
            if not isinstance(classe, str) or not classe or classe in classes:
                raise ValueError(f"Classe ambigua ou duplicada: {classe}")
            classes[classe] = ident
        catalogo[ident] = raio
    if not catalogo:
        raise ValueError("Catalogo vazio")
    return catalogo, classes


def carregar_catalogo():
    return carregar_identidades()[0]


def resolver_identidade(classe, classes):
    return classes.get(classe)


# V304: exclusao restrita de falsos positivos das rodas.
# Dimensoes experimentais, nao constituem segmentacao validada.
def identificar_roda(objeto, robot, H):
    if objeto["class_name"] != "clock":
        return None
    box = np.asarray(objeto["bounding_box_px"], dtype=float)
    if box.shape != (4,) or not np.isfinite(box).all():
        return None
    x1, y1, x2, y2 = box
    if not (x2 > x1 and y2 > y1):
        return None
    centro = np.asarray(robot["robot_center_xy_cm"], dtype=float)
    cx, cy, altura = robot["camera_xyz_cm"]
    camera = np.array([cx, cy])
    theta = math.radians(robot["robot_heading_deg"])
    frente = np.array([math.cos(theta), math.sin(theta)])
    lateral = np.array([-math.sin(theta), math.cos(theta)])
    if not np.isfinite([*centro, cx, cy, altura, theta]).all() or altura <= 4.5:
        return None
    inversa = np.linalg.inv(H)
    base = cv2.perspectiveTransform(np.array([[[(x1+x2)/2, y2]]]), H)[0,0]
    longitudinal = float((base-centro) @ frente)
    transversal = float((base-centro) @ lateral)
    if not (abs(longitudinal) <= 2.0 and 3.5 <= abs(transversal) <= 6.5):
        return None
    lado = 1 if transversal > 0 else -1
    pontos = []
    for a in (-2.5, 2.5):
        for b in (3.5, 6.5):
            for z in (0., 4.5):
                xy = centro + a*frente + lado*b*lateral
                pontos.append(camera + (xy-camera)/(1-z/altura))
    pixels = cv2.perspectiveTransform(np.array(pontos).reshape(-1,1,2), inversa).reshape(-1,2)
    if not np.isfinite(pixels).all():
        return None
    lo, hi = pixels.min(axis=0), pixels.max(axis=0)
    # Caixa pequena e inteiramente contida na projecao local da roda.
    if not (x1 >= lo[0] and y1 >= lo[1] and x2 <= hi[0] and y2 <= hi[1]
            and x2-x1 <= .85*(hi[0]-lo[0]) and y2-y1 <= .85*(hi[1]-lo[1])):
        return None
    return {"class_name": "clock", "confidence": objeto["confidence"],
            "bounding_box_px": box.tolist(), "lado": lado,
            "motivo": "compatibilidade_geometrica_roda_experimental"}


def identificar_corpo(objeto, robot, H, marcador):
    # Exigir que a caixa contenha o marcador inteiro e seja compatível
    # com a projeção do volume nominal do próprio robô.
    box = np.asarray(objeto["bounding_box_px"], dtype=float)
    if box.shape != (4,) or not np.isfinite(box).all():
        return None
    lo, hi = box[:2], box[2:]
    if np.any(hi <= lo):
        return None
    vertices = np.asarray(marcador["vertices"], dtype=float)
    if not np.all((vertices >= lo) & (vertices <= hi)):
        return None
    centro = np.asarray(robot["robot_center_xy_cm"], dtype=float)
    cx, cy, h = robot["camera_xyz_cm"]
    camera = np.array([cx, cy])
    theta = math.radians(robot["robot_heading_deg"])
    if not np.isfinite([*centro, cx, cy, h, theta]).all() or h <= 6.5:
        return None
    frente = np.array([math.cos(theta), math.sin(theta)])
    lateral = np.array([-math.sin(theta), math.cos(theta)])
    pontos = [camera + (centro+a*frente+b*lateral-camera)/(1-z/h)
              for a in (-3., 7.8) for b in (-5.5, 5.5) for z in (0., 6.5)]
    px = cv2.perspectiveTransform(np.array(pontos).reshape(-1,1,2), np.linalg.inv(H)).reshape(-1,2)
    if not np.isfinite(px).all():
        return None
    minimo, maximo = px.min(axis=0), px.max(axis=0)
    # Tolerância experimental de 10% da caixa projetada.
    tol = .10*(maximo-minimo)
    if np.any(lo < minimo-tol) or np.any(hi > maximo+tol):
        return None
    inter = np.maximum(0, np.minimum(hi,maximo)-np.maximum(lo,minimo))
    area = np.prod(hi-lo)
    if np.prod(inter)/area < .90 or area < .30*np.prod(maximo-minimo):
        return None
    return {"class_name": objeto["class_name"], "confidence": objeto["confidence"],
            "bounding_box_px": box.tolist(), "motivo": "corpo_robot_com_marcador_experimental"}


def localizar_objeto(imagem_path, yolo, pasta, target=TARGET_CLASS, radius=TARGET_RADIUS_CM):

    config = carregar_configuracao(
        CONFIG_PATH
    )

    imagem = cv2.imread(str(imagem_path))

    if imagem is None:
        raise RuntimeError("Imagem invalida.")

    if (
        Path(yolo["image"]).resolve()
        != imagem_path.resolve()
    ):
        raise RuntimeError("Imagem YOLO incompatível.")

    if yolo["image_resolution_px"] != [
        imagem.shape[1], imagem.shape[0]
    ]:
        raise RuntimeError("Resolucao incompatível.")

    marcadores, _, _, _ = detetar_marcadores(
        imagem, required_ids={0, 10, 11, 12, 13}
    )

    H, _, _, _, _ = calcular_homografia(
        marcadores,
        config
    )

    largura = config["arena"]["width_cm"]
    comprimento = config["arena"]["length_cm"]

    catalogo, classes = carregar_identidades()
    if target not in catalogo:
        raise ValueError("Alvo inativo ou desconhecido")
    folgas = {i["id"]: float(i.get("clearance_cm", 8.0)) for i in carregar_json(ROOT / "config/objetos/objetos_alvo.json")["objetos"] if i["ativo"]}
    if any(not math.isfinite(v) or v < 8 for v in folgas.values()):
        raise ValueError("Distancia livre invalida")
    alvos = []
    obstaculos = []
    objetos_localizados = []
    exclusoes = []
    robot = carregar_json(pasta / "thymio/thymio_localizacao.json")
    if Path(robot["image"]).resolve() != imagem_path.resolve() or not robot["detected"]:
        raise RuntimeError("Localizacao do robot incompatível")

    for objeto in yolo["objects"]:


        confianca = objeto["confidence"]

        if (
            not math.isfinite(confianca)
            or confianca < MIN_CONFIDENCE
        ):
            continue

        ponto = np.asarray(
            objeto["ground_reference_px"],
            dtype=np.float64
        ).reshape(1, 1, 2)

        ponto_cm = cv2.perspectiveTransform(
            ponto, H
        ).reshape(2)

        x, y = map(float, ponto_cm)

        if not np.isfinite(ponto_cm).all():
            continue

        if not (
            0 <= x <= largura
            and 0 <= y <= comprimento
        ):
            continue

        classe = objeto["class_name"]
        ident = resolver_identidade(classe, classes)
        if ident is None:
            roda = identificar_roda(objeto, robot, H)
            if roda is None:
                roda = identificar_corpo(objeto, robot, H, marcadores[0])
            if roda is not None:
                exclusoes.append(roda)
                guardar_json(pasta / "deteccoes_robot.json", exclusoes)
                print("Detecao compativel com o proprio robot:", roda, flush=True)
                continue
            raise RuntimeError(f"Objeto sem dimensoes configuradas: {classe}")
        raio = max(catalogo[ident], radius) if ident == target else catalogo[ident]
        obstaculos.append((x, y, raio))
        localizado = {"object_id": ident, "class_name": classe, "radius_cm": raio,
                       "confidence": confianca, "position_xy_cm": [x, y],
                       "clearance_cm": folgas[ident],
                       "inside_arena": True}
        objetos_localizados.append(localizado)
        if ident == target:
            alvos.append(localizado)

    for ident in catalogo:
        if sum(o["object_id"] == ident for o in objetos_localizados) != 1:
            raise RuntimeError(f"Esperado exatamente um objeto configurado: {ident}")

    if len(alvos) != 1:
        raise RuntimeError(
            f"Esperado um alvo unico; encontrados: {len(alvos)}"
        )

    resultado = {
        "status": "experimental_target_localization",
        "image": str(imagem_path),
        "target": alvos[0],
        "target_count": len(alvos),
        "obstaculos": obstaculos,
        "objetos": objetos_localizados,
        "deteccoes_robot": exclusoes,
        "ground_reference_validated": False,
        "autorizacao_fisica": False
    }

    guardar_json(
        pasta / "localizacao_objeto.json",
        resultado
    )

    return resultado


# =========================================================
# VERIFICACAO GEOMETRICA
# =========================================================

LINEAR_SLOW_PREDICTION_CM = 2.0  # hipotese experimental

def _verificar_movimento(decisao, obstaculos=None):

    inicio = np.asarray(
        decisao["robot_position_cm"],
        dtype=float
    )

    fim = inicio.copy()

    comando = decisao["decision"]
    distancia = 0.0

    if comando in ("MOVE_FORWARD", "MOVE_FORWARD_SLOW"):

        theta = math.radians(
            decisao["robot_heading_deg"]
        )

        duracao = decisao["impulse"]["duracao_s"]

        if not math.isfinite(duracao) or duracao != 0.5:
            raise ValueError("Duracao V200 invalida.")

        distancia = (LINEAR_SLOW_PREDICTION_CM if comando == "MOVE_FORWARD_SLOW"
                     else LINEAR_SPEED_PREDICTION_CM_S * duracao)

        fim += distancia * np.array([
            math.cos(theta),
            math.sin(theta)
        ])

    tx, ty = decisao["target_position_cm"]

    if obstaculos is None:
        obstaculos = [(tx, ty, decisao.get("target_radius_cm", TARGET_RADIUS_CM))]
    seguranca = verificar_pose_varrida(inicio, decisao["robot_heading_deg"],
        "MOVE_FORWARD" if comando == "MOVE_FORWARD_SLOW" else comando, distancia, obstaculos)

    return {
        "centro_inicial_cm": inicio.tolist(),
        "centro_previsto_cm": fim.tolist(),
        "deslocamento_previsto_cm": distancia,
        "seguranca": seguranca
    }


# =========================================================
# EXECUCAO PRINCIPAL
# =========================================================

def verificar_movimento(decisao, obstaculos=None):
    # Mantem a interface do ciclo V305; atualiza a decisao apenas se
    # o impulso alternativo passar pelo mesmo filtro geometrico.
    if obstaculos is not None:
        obstaculos = tuple(obstaculos)
    normal = _verificar_movimento(decisao, obstaculos)
    if decisao["decision"] != "MOVE_FORWARD":
        return normal
    perto = decisao["distance_to_target_cm"] - decisao["stop_distance_cm"] < normal["deslocamento_previsto_cm"]
    if normal["seguranca"]["geometria_aceite"] and not perto:
        return normal
    lenta = dict(decisao, decision="MOVE_FORWARD_SLOW", impulse={
        "motor_esquerdo": 100, "motor_direito": 100, "duracao_s": 0.5})
    alternativa = _verificar_movimento(lenta, obstaculos)
    if alternativa["seguranca"]["geometria_aceite"]:
        decisao.update(lenta)
        alternativa["alternativa_v200"] = normal
        print("Aproximacao lenta V100 selecionada.", flush=True)
        return alternativa
    if perto:
        alternativa["alternativa_v200"] = normal
        decisao.update(lenta)
        return alternativa
    normal["alternativa_v100"] = alternativa
    return normal


def main():

    import argparse
    p=argparse.ArgumentParser()
    p.add_argument("--target", choices=list(carregar_catalogo()), default=TARGET_CLASS)
    p.add_argument("--radius-cm", type=float, default=None)
    args=p.parse_args()
    if args.radius_cm is None: args.radius_cm = carregar_catalogo()[args.target]
    if not math.isfinite(args.radius_cm) or args.radius_cm<=0: p.error("Raio invalido")
    pasta = criar_sessao()

    print("\nSessao:", pasta)

    try:

        # 1. Capturar uma imagem nova.
        imagem = capturar_imagem(pasta)

        # 2. Localizar o Thymio.
        robot = localizar_thymio(
            imagem, pasta
        )

        # 3. Detetar o objeto.
        yolo = detetar_objeto(
            imagem, pasta, args.target
        )

        # 4. Localizar o objeto.
        objeto = localizar_objeto(
            imagem, yolo, pasta, args.target, args.radius_cm
        )

        # 5. Calcular a decisao.
        decisao = decidir(robot, objeto)

        # 6. Verificar a geometria.
        verificacao = verificar_movimento(
            decisao, objeto["obstaculos"]
        )

        resultado = {
            "status": "simulation_only",
            "image": str(imagem),
            "decisao": decisao,
            "verificacao": verificacao,
            "motores_acionados": False,
            "autorizacao_fisica": False
        }

        if decisao["decision"] == "STOP":

            resultado["comando_final"] = "STOP"

        elif verificacao["seguranca"][
            "geometria_aceite"
        ]:

            resultado["comando_final"] = (
                decisao["decision"]
            )

        else:

            resultado["comando_final"] = (
                "STOP_SECURITY"
            )

        guardar_json(
            pasta / "resultado.json",
            resultado
        )

        print("\nRESULTADO INTEGRADO")

        print(json.dumps(
            resultado,
            indent=4,
            ensure_ascii=False
        ))

    except Exception as erro:

        resultado = {
            "status": "error",
            "error": str(erro),
            "comando_final": "STOP",
            "motores_acionados": False,
            "autorizacao_fisica": False
        }

        guardar_json(
            pasta / "resultado.json",
            resultado
        )

        print(json.dumps(
            resultado,
            indent=4
        ))

        sys.exit(1)

    finally:

        print("\nEvidencias:", pasta)


if __name__ == "__main__":
    main()
