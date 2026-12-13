from pathlib import Path
import json
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
IMAGES = ROOT / 'evidencias/calibracao_intrinseca/nova_sessao_20261123'
OUT = ROOT / 'config/camera'
OLD = OUT / 'imx500_intrinsics_modelo_simples.json'
PATTERN = (9, 6)
SQUARE_M = 0.02


def evaluate_fixed(K, D, objects, images):
    per = []
    for obj, img in zip(objects, images):
        ok, rv, tv = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            raise RuntimeError('Falha de solvePnP na avaliação do modelo atual')
        projected, _ = cv2.projectPoints(obj, rv, tv, K, D)
        per.append(float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - img.reshape(-1, 2))**2, axis=1)))))
    return per


def main():
    files = [IMAGES / f'xadrez_{i:02d}.jpg' for i in range(1, 19)]
    if not all(p.is_file() for p in files):
        raise FileNotFoundError('Faltam imagens xadrez_01.jpg a xadrez_18.jpg')
    with OLD.open(encoding='utf-8') as f:
        old = json.load(f)
    size = (int(old['image_width']), int(old['image_height']))
    K0 = np.asarray(old['camera_matrix'], dtype=np.float64)
    D0 = np.asarray(old['distortion_coefficients'], dtype=np.float64).reshape(-1, 1)
    if K0.shape != (3, 3) or D0.size != 5:
        raise ValueError('Formato intrínseco inesperado')
    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), dtype=np.float32)
    obj[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE_M
    objects, images = [], []
    for p in files:
        frame = cv2.imread(str(p))
        if frame is None or (frame.shape[1], frame.shape[0]) != size:
            raise ValueError(f'Imagem ilegível ou resolução diferente: {p}')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCornersSB(gray, PATTERN,
            flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if not ok or corners is None or len(corners) != 54:
            raise ValueError(f'Padrão não encontrado: {p.name}')
        objects.append(obj.copy())
        images.append(corners.astype(np.float32))

    print('\n=== MODELO A: ATUAL (sem reajustar parâmetros) ===')
    errors_a = evaluate_fixed(K0, D0, objects, images)
    print('RMS médio por imagem:', f'{np.mean(errors_a):.4f}', 'px')

    # B: fx=fy, cx/cy fixos, distorção tangencial nula, apenas k1 livre.
    flags_b = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_ASPECT_RATIO |
               cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_ZERO_TANGENT_DIST |
               cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 |
               cv2.CALIB_FIX_K4 | cv2.CALIB_FIX_K5 | cv2.CALIB_FIX_K6)
    print('\n=== MODELO B: K1 SIMPLIFICADO REAJUSTADO ===')
    rms_b, Kb, Db, _, _ = cv2.calibrateCamera(objects, images, size,
        K0.copy(), D0.copy(), flags=flags_b)
    print('RMS:', f'{rms_b:.4f}', 'px')
    print('K:\n', Kb, '\nD:', Db.ravel())

    # C: modelo convencional com fx, fy, cx, cy, k1, k2, p1, p2, k3 livres.
    print('\n=== MODELO C: STANDARD 5 COEFICIENTES ===')
    rms_c, Kc, Dc, _, _ = cv2.calibrateCamera(objects, images, size,
        K0.copy(), np.zeros((5, 1), dtype=np.float64),
        flags=cv2.CALIB_USE_INTRINSIC_GUESS)
    print('RMS:', f'{rms_c:.4f}', 'px')
    print('K:\n', Kc, '\nD:', Dc.ravel())

    report = {
        'status': 'experimental_training_only',
        'images': [p.name for p in files], 'image_size': list(size),
        'pattern_size': list(PATTERN), 'square_size_m': SQUARE_M,
        'A_existing': {'K': K0.tolist(), 'D': D0.ravel().tolist(),
                       'mean_per_image_rms_px': float(np.mean(errors_a)),
                       'per_image_rms_px': dict(zip((p.name for p in files), errors_a))},
        'B_k1_refit': {'K': Kb.tolist(), 'D': Db.ravel().tolist(), 'rms_px': float(rms_b), 'flags': flags_b},
        'C_standard': {'K': Kc.tolist(), 'D': Dc.ravel().tolist(), 'rms_px': float(rms_c)}
    }
    OUT.mkdir(parents=True, exist_ok=True)
    destination = OUT / 'comparacao_intrinsecos_20261123.json'
    if destination.exists():
        raise FileExistsError(f'Já existe {destination}; preservar resultados existentes')
    with destination.open('w', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print('\nRelatório:', destination)
    print('ATENÇÃO: RMS de treino não valida exatidão métrica nem generalização.')


if __name__ == '__main__':
    main()
