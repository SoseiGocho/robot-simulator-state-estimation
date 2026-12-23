# 補助スクリプト

C++ シミュレーターの出力を処理する Python スクリプト集です。

これは [`uv`](https://docs.astral.sh/uv/) スクリプトプロジェクトです。初回実行時にバーチャル環境が作成されます。

## 実験タスクランナー

シミュレーションを実行し、成果物をタイムスタンプ付きディレクトリに整理します。

```bash
cd script
uv sync
uv run run_experiment.py --duration 20 --seed 7
```

実行すると `runs/20251209_143022/` のようなディレクトリが作成され、以下が保存されます。

| ファイル | 内容 |
| --- | --- |
| `output.csv` | 軌跡（シミュレーターの標準出力） |
| `gps.csv` | GPS 観測値 |
| `encoders.csv` | エンコーダ観測値（エンコーダが有効かつ `--encoders-out csv` の時に書き込まれる。`time,delta_counts_left,delta_counts_right`） |
| `estimate.csv` | 推定値（推定器が有効かつ `--estimator-out csv` の時に書き込まれる。`time,est_x,est_y,est_theta`） |
| `metrics.csv` | 推定誤差指標（推定器が有効かつ `--metrics-out csv` の時に書き込まれる。`time,distance,theta_error`） |
| `config.json` | 有効な設定（既定値 ← ベース設定 ← CLI 上書きのマージ結果。常に保存） |
| `run.log` | 実行コマンドと stdout / stderr |

保存される `config.json` は、C++ CLI の `--config` でそのまま再実行できる設定です。

主なオプションは以下のとおりです。C++ CLI と同じ意味のオプションを受け取ります。

| オプション | 意味 |
| --- | --- |
| `--config` | 設定 JSON ファイルのパス |
| `--v` | 直線速度 [m/s] |
| `--w` | 角速度 [rad/s] |
| `--dt` | 時間刻み [s] |
| `--duration` | シミュレーション時間 [s] |
| `--seed` | 乱数シード |
| `--simulator-integrator` | 真の軌跡の積分手法 (`euler` / `rk4` / `exact`、既定: `exact`) |
| `--initial-x` / `--initial-y` / `--initial-theta` | 初期状態 |
| `--out` | 軌跡の出力形式 (`csv` / `none`) |
| `--process-noise` | 真の軌跡へのプロセスノイズ付加 (`on` / `off`) |
| `--process-noise-sigma-x` | プロセスノイズの x 成分スペクトル密度 [m/sqrt(s)] |
| `--process-noise-sigma-y` | プロセスノイズの y 成分スペクトル密度 [m/sqrt(s)] |
| `--process-noise-sigma-theta` | プロセスノイズの theta 成分スペクトル密度 [rad/sqrt(s)] |
| `--gps` | GPS センサ (`on` / `off`) |
| `--gps-period` | GPS 観測間隔 [s] |
| `--gps-noise` | ノイズ付加 (`on` / `off`) |
| `--gps-noise-type` | ノイズの種類（`gaussian`、`uniform`、`spike`、`+` 区切り） |
| `--gps-noise-sigma` | ガウスノイズの標準偏差 [m] |
| `--gps-noise-range` | 一様ノイズの半幅 [m] |
| `--gps-noise-spike-probability` | スパイクノイズの発生確率（軸ごと） |
| `--gps-noise-spike-sigma` | スパイクノイズの標準偏差 [m] |
| `--gps-out` | GPS 観測の出力形式 (`csv` / `none`) |
| `--robot-wheel-radius` | 車輪半径 [m] |
| `--robot-track-width` | トレッド幅（車輪間距離）[m] |
| `--robot-counts-per-revolution` | エンコーダ分解能 [counts/rev] |
| `--encoders` | ホイールエンコーダセンサ (`on` / `off`) |
| `--encoders-period` | エンコーダ観測間隔 [s] |
| `--encoders-out` | エンコーダ観測の出力形式 (`csv` / `none`) |
| `--estimator` | 状態推定器の実行 (`on` / `off`) |
| `--estimator-type` | 推定器の種類 (`ekf` / `kf`) |
| `--estimator-integrator` | 推定器の積分手法 (`euler` / `rk4` / `exact`、既定: `rk4`。`--estimator-type kf` 時は `exact` 不可) |
| `--estimator-q-x` | 推定器プロセスノイズの x 成分スペクトル密度 [m/sqrt(s)] |
| `--estimator-q-y` | 推定器プロセスノイズの y 成分スペクトル密度 [m/sqrt(s)] |
| `--estimator-q-theta` | 推定器プロセスノイズの theta 成分スペクトル密度 [rad/sqrt(s)] |
| `--estimator-r-x` | 観測ノイズの標準偏差 x [m]（既定: GPS ノイズ共分散から導出） |
| `--estimator-r-y` | 観測ノイズの標準偏差 y [m]（既定: GPS ノイズ共分散から導出） |
| `--estimator-p0-x` | 初期推定誤差の標準偏差 x [m] |
| `--estimator-p0-y` | 初期推定誤差の標準偏差 y [m] |
| `--estimator-p0-theta` | 初期推定誤差の標準偏差 theta [rad] |
| `--estimator-out` | 推定値の出力形式 (`csv` / `none`) |
| `--metrics-out` | 推定誤差指標の出力形式 (`csv` / `none`) |
| `--runs-dir` | 実行結果の保存先ディレクトリ（既定: `runs`） |

出力パス（`--output` / `--gps-output` / `--encoders-output` / `--estimator-output` / `--metrics-output`）はランナーが実行ディレクトリへ強制します。

## 軌跡のプロット

C++ シミュレーターが CSV で出力した軌跡をプロットします。

```bash
cd script
uv sync
uv run plot_trajectory.py ../output.csv -o trajectory.png
```

プロットは既定でカレントディレクトリの `trajectory.png` として保存されます。

### プロットの内容

プロットは 2 段の図で構成されています。上段が平面内の軌跡（開始点は緑、終点は赤）、下段が各チャンネル（`x`、`y`、`theta`）の時間変化です。