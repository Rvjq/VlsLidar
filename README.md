# VLS-H5 – captura em trilho e reconstrução 3D

Ligação no adaptador USB: TX, RX e GND do LiDAR. Alimente o LiDAR pela
fonte e ligue o GND da fonte junto com o GND do adaptador.

## 1. Capturar

    uv run capture.py              # porta COM3
    uv run capture.py -p COM5      # outra porta
    uv run capture.py --step 2     # outro passo (padrão: 0,5 cm)

Em cada posição: digite a posição em cm, clique **Capturar** (ou aperte
espaço) e espere a mensagem ficar verde. As capturas vão para
`capturas/sessao_<data>.csv`. Para continuar uma sessão:
`uv run capture.py -o capturas/sessao_XXXX.csv`.

## 2. Reconstruir

    uv run reconstruct.py          # usa a sessão mais recente

Abre o visualizador 3D no navegador (usa a placa de vídeo) e gera um `.html`
e um `.ply` ao lado do CSV. O `.html` pode ser aberto de novo depois, sem
rodar nada. O `.ply` abre no CloudCompare ou no MeshLab.

No visualizador: cor por distância, intensidade ou trilho; filtro de
distância mínima e máxima; fatias por intervalo ou uma por vez (setas ← →),
com as outras em cinza; esconder fatias pela lista; vistas Frente, Topo,
Lateral e 3D; transferidor com os ângulos do sensor.

O plano de varredura do LiDAR deve ficar perpendicular ao trilho.
