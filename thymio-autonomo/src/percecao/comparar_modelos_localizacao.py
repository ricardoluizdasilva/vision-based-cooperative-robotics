#!/usr/bin/env python3
"""Compara modelos de localização, mantendo os 4 diagonais fora do treino.

Execução na raiz do projeto:
    python src/percecao/comparar_modelos_localizacao.py
"""
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
POSE_DIR = ROOT / 'evidencias/localizacao_3d/sessao_controlada'
EXTRINSICS = ROOT / 'config/camera/imx500_extrinsics_sessao_controlada.json'
OUTPUT = POSE_DIR / 'comparacao_modelos_localizacao.json'

POINTS = {
    'centro': ('aruco_centro_pose.json', (25, 30)),
    'esquerda': ('aruco_esquerda_pose.json', (15, 30)),
    'direita': ('aruco_direita_pose.json', (35, 30)),
    'superior': ('aruco_superior_pose.json', (25, 40)),
    'inferior': ('aruco_inferior_pose.json', (25, 20)),
    'esquerda_fundo': ('aruco_esquerda_fundo_pose.json', (15, 40)),
    'direita_fundo': ('aruco_direita_fundo_pose.json', (35, 40)),
    'esquerda_frente': ('aruco_esquerda_frente_pose.json', (15, 20)),
    'direita_frente': ('aruco_direita_frente_pose.json', (35, 20)),
}
TRAIN = list(POINTS)[:5]
TEST = list(POINTS)[5:]


def fit_similarity(x, y):
    """2D Procrustes: escala uniforme positiva, rotação e translação."""
    xm, ym = x.mean(axis=0), y.mean(axis=0)
    xc, yc = x - xm, y - ym
    u, s, vt = np.linalg.svd(xc.T @ yc)
    d = np.eye(2)
    if np.linalg.det(u @ vt) < 0:
        d[-1, -1] = -1
    rotation = u @ d @ vt  # para pontos em linhas: x @ rotation
    scale = float(np.sum(s * np.diag(d)) / np.sum(xc ** 2))
    translation = ym - scale * xm @ rotation
    return scale, rotation, translation


def fit_affine(x, y):
    """Afim 2D por mínimos quadrados; 6 parâmetros, sem regularização."""
    design = np.column_stack((x, np.ones(len(x))))
    params, _, rank, _ = np.linalg.lstsq(design, y, rcond=None)
    if rank < 3:
        raise ValueError('Pontos insuficientes para ajuste afim.')
    return params


def summary(errors):
    values = np.asarray(errors, dtype=float)
    return {'rms_xy_cm': float(np.sqrt(np.mean(values**2))),
            'mean_xy_cm': float(np.mean(values)),
            'max_xy_cm': float(np.max(values))}


def main():
    with EXTRINSICS.open(encoding='utf-8') as f:
        extr = json.load(f)
    R = np.asarray(extr['rotation_camera_to_arena'], dtype=float)
    t = np.asarray(extr['translation_camera_to_arena_m'], dtype=float)
    if R.shape != (3, 3) or t.shape != (3,):
        raise ValueError('Dimensões inválidas de R ou t.')

    data = {}
    for name, (filename, xy_cm) in POINTS.items():
        path = POSE_DIR / filename
        with path.open(encoding='utf-8') as f:
            pose = json.load(f)
        if pose['marker_id'] != 0 or not np.isclose(pose['marker_size_m'], 0.04):
            raise ValueError(f'ArUco incompatível: {filename}')
        xyz = np.asarray(pose['translation_camera_m'], dtype=float)
        if xyz.shape != (3,) or not np.isfinite(xyz).all():
            raise ValueError(f'Translação inválida: {filename}')
        arena_xy = (R @ xyz + t)[:2] * 100
        data[name] = {'input_xy_cm': arena_xy,
                      'expected_xy_cm': np.asarray(xy_cm, dtype=float)}

    x = np.array([data[n]['input_xy_cm'] for n in TRAIN])
    y = np.array([data[n]['expected_xy_cm'] for n in TRAIN])
    scale, rot, trans = fit_similarity(x, y)
    affine = fit_affine(x, y)

    def predict(model, input_xy):
        if model == 'rigido_atual':
            return input_xy
        if model == 'similaridade_2d':
            return scale * input_xy @ rot + trans
        return np.append(input_xy, 1.0) @ affine

    models = ['rigido_atual', 'similaridade_2d', 'afim_2d']
    results = {}
    print('\n=== COMPARAÇÃO DE MODELOS DE LOCALIZAÇÃO ===')
    print('Treino: 5 pontos centrais | Validação: 4 diagonais independentes')
    for model in models:
        records = {}
        for name in POINTS:
            expected = data[name]['expected_xy_cm']
            estimated = predict(model, data[name]['input_xy_cm'])
            diff = estimated - expected
            records[name] = {
                'group': 'train' if name in TRAIN else 'validation',
                'expected_xy_cm': expected.tolist(),
                'estimated_xy_cm': estimated.tolist(),
                'dx_cm': float(diff[0]), 'dy_cm': float(diff[1]),
                'error_xy_cm': float(np.linalg.norm(diff)),
            }
        train_stats = summary([records[n]['error_xy_cm'] for n in TRAIN])
        test_stats = summary([records[n]['error_xy_cm'] for n in TEST])
        results[model] = {'train': train_stats, 'validation': test_stats,
                          'points': records}
        print(f'\n{model}')
        print(f"  RMS treino: {train_stats['rms_xy_cm']:.3f} cm")
        print(f"  RMS validação: {test_stats['rms_xy_cm']:.3f} cm")
        print(f"  Máximo validação: {test_stats['max_xy_cm']:.3f} cm")
        for name in TEST:
            p = records[name]
            print(f"  {name:18s} erro={p['error_xy_cm']:.3f} cm "
                  f"(dX={p['dx_cm']:+.3f}, dY={p['dy_cm']:+.3f})")

    baseline = results['rigido_atual']
    base_worst = baseline['points']['direita_frente']['error_xy_cm']
    base_rms = baseline['validation']['rms_xy_cm']
    improvements = {}
    print('\n=== DIFERENCIAL FACE AO MODELO ATUAL ===')
    for model in models[1:]:
        new_worst = results[model]['points']['direita_frente']['error_xy_cm']
        new_rms = results[model]['validation']['rms_xy_cm']
        delta_worst = base_worst - new_worst
        delta_rms = base_rms - new_rms
        improvements[model] = {
            'direita_frente_erro_anterior_cm': base_worst,
            'direita_frente_erro_novo_cm': new_worst,
            'direita_frente_reducao_cm': delta_worst,
            'direita_frente_reducao_percent': 100 * delta_worst / base_worst,
            'rms_validacao_reducao_cm': delta_rms,
            'rms_validacao_reducao_percent': 100 * delta_rms / base_rms,
        }
        print(f'{model}:')
        print(f'  Direita-frente: {base_worst:.3f} -> {new_worst:.3f} cm '
              f'(redução {delta_worst:+.3f} cm, {100*delta_worst/base_worst:+.1f}%)')
        print(f'  RMS validação: {base_rms:.3f} -> {new_rms:.3f} cm '
              f'(redução {delta_rms:+.3f} cm, {100*delta_rms/base_rms:+.1f}%)')

    # Seleção baseada exclusivamente nos 4 pontos independentes.
    best = min(models, key=lambda m: results[m]['validation']['rms_xy_cm'])
    print(f'\nMenor RMS independente nesta experiência: {best}')
    print('Nota: selecionar um modelo com estes pontos torna-os dados de seleção;')
    print('serão necessários outros pontos novos para confirmação final.')
    report = {
        'status': 'experimental',
        'extrinsics_file': str(EXTRINSICS),
        'train_points': TRAIN, 'validation_points': TEST,
        'models': results, 'differentials': improvements,
        'best_on_current_validation': best,
        'similarity_parameters': {'scale': scale, 'rotation_row_vectors': rot.tolist(),
                                  'translation_cm': trans.tolist()},
        'affine_parameters_row_vectors': affine.tolist(),
        'warning': 'Modelos 2D válidos apenas para a altura fixa do marcador (7,3 cm). '
                   'Não usar para navegação antes de nova validação independente.'
    }
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    with OUTPUT.open('w', encoding='utf-8') as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    print('\nRelatório:', OUTPUT)


if __name__ == '__main__':
    main()
