"""
Calibracao camera -> referencial do robo (homografia).

Como usar:
  1. Coloque 4 ou mais marcas (pode ser um cubo ou um papel) em posicoes cujas
     coordenadas X, Y (em mm, relativas ao eixo da base do robo, mesmo referencial
     do codigo do ESP32) voce conhece. Espalhe as marcas pelo tabuleiro todo.
  2. python calibrar_camera.py
  3. Clique em cada marca na imagem e digite no terminal "X Y" em mm.
  4. Tecle ENTER na janela quando terminar (minimo 4 pontos). Gera calibracao.json.

No detector, use:
    from calibrar_camera import carregar_calibracao, pixel_para_mm
    H = carregar_calibracao()
    x_mm, y_mm = pixel_para_mm(H, cx, cy)
"""
import json
import sys
from pathlib import Path
import cv2
import numpy as np

BASE_DIR = Path(__file__).resolve().parent
ARQUIVO = BASE_DIR / "calibracao.json"


def calcular_homografia(pixels, mm):
    """pixels, mm: listas de (x, y). Retorna H (3x3) e o erro medio em mm."""
    p = np.array(pixels, dtype=np.float32)
    m = np.array(mm, dtype=np.float32)
    if len(p) < 4:
        raise ValueError("Preciso de pelo menos 4 pontos")
    H, _ = cv2.findHomography(p, m, method=0)   # minimos quadrados com todos os pontos
    if H is None:
        raise ValueError("Pontos degenerados (alinhados?). Espalhe mais as marcas.")
    previsto = cv2.perspectiveTransform(p.reshape(-1, 1, 2), H).reshape(-1, 2)
    erro = float(np.mean(np.linalg.norm(previsto - m, axis=1)))
    return H, erro


def pixel_para_mm(H, px, py):
    ponto = np.array([[[px, py]]], dtype=np.float32)
    x, y = cv2.perspectiveTransform(ponto, H)[0, 0]
    return float(x), float(y)


def salvar_calibracao(H, pixels, mm, caminho=ARQUIVO):
    with open(caminho, "w") as f:
        json.dump({"H": H.tolist(), "pixels": pixels, "mm": mm}, f, indent=2)


def carregar_calibracao(caminho=ARQUIVO):
    with open(caminho) as f:
        return np.array(json.load(f)["H"], dtype=np.float64)


def main():
    # aceita indice da webcam (0, 1, ...) ou URL de camera IP (ex.: http://192.168.1.12:8080/video)
    fonte = sys.argv[1] if len(sys.argv) > 1 else "0"
    camera_id = "http://192.168.1.5:8080/video"
    cam = cv2.VideoCapture(camera_id)
    cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)   # mesma resolucao do detector
    cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    if not cam.isOpened():
        print("ERRO: nao abriu a camera")
        return

    pixels, mm = [], []
    clique = {"pos": None}

    def ao_clicar(evento, x, y, flags, param):
        if evento == cv2.EVENT_LBUTTONDOWN:
            clique["pos"] = (x, y)

    cv2.namedWindow("calibracao")
    cv2.setMouseCallback("calibracao", ao_clicar)
    print("Clique numa marca, depois digite 'X Y' em mm no terminal. ENTER na janela = terminar.")

    while True:
        ok, frame = cam.read()
        if not ok:
            print("Erro na captura")
            break
        for i, (px, py) in enumerate(pixels):
            cv2.circle(frame, (int(px), int(py)), 6, (0, 255, 255), 2)
            cv2.putText(frame, str(i + 1), (int(px) + 8, int(py) - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow("calibracao", frame)

        if clique["pos"] is not None:
            px, py = clique["pos"]
            clique["pos"] = None
            try:
                x_mm, y_mm = map(float, input(f"Ponto {len(pixels) + 1} em ({px}, {py}) px -> X Y (mm): ").split())
            except ValueError:
                print("  formato invalido, clique de novo")
                continue
            pixels.append((float(px), float(py)))
            mm.append((x_mm, y_mm))

        tecla = cv2.waitKey(1) & 0xFF
        if tecla in (13, 10):   # ENTER
            break
        if tecla == 27:         # ESC cancela
            pixels = []
            break

    cam.release()
    cv2.destroyAllWindows()

    if len(pixels) < 4:
        print("Calibracao cancelada ou com menos de 4 pontos.")
        return
    H, erro = calcular_homografia(pixels, mm)
    salvar_calibracao(H, pixels, mm)
    print(f"Calibracao salva em {ARQUIVO}. Erro medio nos pontos: {erro:.2f} mm")
    if erro > 3:
        print("Erro alto: confira as coordenadas digitadas ou refaca com marcas mais espalhadas.")


if __name__ == "__main__":
    main()