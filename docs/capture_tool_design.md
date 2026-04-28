# D435 撮影ツール 設計書

**プロジェクト**: d435-noise-modeling
**コンポーネント**: `capture/`
**作成者**: 藤野 大翔
**作成日**: 2026年4月23日
**バージョン**: 1.2

---

## 目次

1. [目的と位置づけ](#1-目的と位置づけ)
2. [要件](#2-要件)
3. [技術選定](#3-技術選定)
4. [アーキテクチャ](#4-アーキテクチャ)
5. [データ仕様](#5-データ仕様)
6. [実験条件](#6-実験条件)
7. [GUI 仕様](#7-gui-仕様)
8. [各モジュールの詳細仕様](#8-各モジュールの詳細仕様)
9. [エラーハンドリング方針](#9-エラーハンドリング方針)
10. [実装ステップ](#10-実装ステップ)

---

## 1. 目的と位置づけ

### 1.1 ツールの目的

本ツール `d435_capture` は、Intel RealSense D435 から平板ターゲットを撮影し、後段のノイズモデリング解析に必要なデータセットを系統的に取得するための GUI アプリケーションである。

距離 8 点 × 角度 6 点 = 48 条件の各々で 100 フレームの深度画像（および同期した RGB / IR 画像）を `.npy` 形式で保存し、再現可能なメタデータと共にディスクに記録する。

### 1.2 研究全体における位置

本ツールは、研究プロジェクト `d435-noise-modeling` の **データ取得フェーズ** を担う。プロジェクト全体は以下の4フェーズで構成される。

| フェーズ | 担当 | 成果物 |
|---------|------|--------|
| **① データ取得** | **本ツール** | `sessions/<timestamp>/` 以下の `.npy` 群とメタデータ |
| ② 解析 | `analysis/` 以下のスクリプト | 各条件の axial / lateral / invalid / flying pixels の数値 |
| ③ モデルフィット | `analysis/fit_model.py` | 回帰係数（`model/coefficients.json`）|
| ④ Gazebo 統合 | `model/d435_noise_model.py` | 改修版 `DepthImageNoiser` |

本ツールの責任範囲は、**「センサから生データを取得し、解析が再現可能な形でディスクに残すこと」までであり、解析・モデルフィット・Gazebo 統合は含まない**。

### 1.3 ツールの非目的（明示的に含まないもの）

- ノイズ解析（時系列標準偏差の計算、エッジ検出、回帰フィット）
- 深度画像の事後処理（フィルタリング、補正、変換）
- ROS との統合（rosbag 出力、ROS ノードとしての動作）
- 自動化された測定シーケンス（ターゲット移動の自動制御）
- 画像のリアルタイム保存以外のデータ加工

### 1.4 想定ユーザーと運用前提

- **想定ユーザー**: 藤野大翔（本人）のみ
- **想定運用環境**: 研究PC（Ubuntu 22.04, Python 3.10+）
- **運用形態**: 実験時にローカル起動、終了後はデータをディスクに残す
- **想定運用期間**: M1 の実験期間中（数ヶ月）。長期メンテナンスは想定しない

---

## 2. 要件

### 2.1 機能要件 (Functional Requirements)

#### F-1: カメラ接続管理

- F-1.1: ユーザーの操作（ボタン）により D435 への接続を開始できる
- F-1.2: 接続失敗時はエラー内容を画面に表示する
- F-1.3: アプリ終了時にカメラを安全に切断する
- F-1.4: 接続成功後、カメラのシリアル番号・ファームウェアバージョンを画面に表示する

#### F-2: ストリーム取得

- F-2.1: Depth (1280×720, Z16, 30fps) を取得できる
- F-2.2: Color (1280×720, RGB8, 30fps) を取得できる
- F-2.3: Infrared Left (1280×720, Y8, 30fps) を取得できる
- F-2.4: Infrared Right (1280×720, Y8, 30fps) を取得できる
- F-2.5: Depth は Color フレームに整列 (`rs.align`) された状態で取得する
- F-2.6: Visual Preset を `Default` に設定する
- F-2.7: IR エミッタを ON にする (Active Stereo の特性を出すため)

#### F-3: ライブビュー

- F-3.1: 取得中の Depth / Color / IR Left / IR Right を 2×2 グリッドで表示する
- F-3.2: Depth は JET カラーマップで可視化する（範囲 0.2–1.5 m、範囲外と無効値は黒）
- F-3.3: 現在選択中の距離条件に応じた中央 ROI 矩形を Depth ビュー上に重畳表示する
- F-3.4: 表示 FPS を画面に表示する
- F-3.5: ライブビューはカメラ接続成功直後から自動的に開始される

#### F-4: セッション管理

- F-4.1: 「New Session」操作により、新しいセッションディレクトリを作成する
- F-4.2: セッションディレクトリ名はタイムスタンプ (`YYYY-MM-DD_HHMMSS`) とする
- F-4.3: セッション情報 (`session_info.json`) を作成する: カメラ情報、深度スケール、解像度等
- F-4.4: セッション中に追加された全条件のサマリー (`metadata.csv`) を逐次更新する

#### F-5: 撮影 (Capture)

- F-5.1: ユーザーは GUI 上で距離 (8 候補) と角度 (6 候補) を選択できる
- F-5.2: 「Start Capture」操作により、選択された条件で撮影を開始する
- F-5.3: 撮影は以下の3フェーズで構成される:
  - F-5.3.1: 振動収束待ち (5 秒、進捗バーで可視化)
  - F-5.3.2: 100 フレーム連続取得 (進捗バーで可視化)
  - F-5.3.3: メタデータ書き出し
- F-5.4: 撮影中もライブビューは維持される
- F-5.5: 撮影中はユーザーがいつでも「Cancel」操作で中断できる
- F-5.6: フレーム取得失敗が連続して 5 回以上発生した場合、撮影を失敗として終了する

#### F-6: データ保存

- F-6.1: 各フレームの Depth / Color / IR L / IR R を独立した `.npy` ファイルとして保存する
- F-6.2: Depth はメートル単位の `float32` で保存する（unit-to-meter 変換を保存前に適用）
- F-6.3: 各条件はサブディレクトリ (`z030_theta00/` 等) に格納する
- F-6.4: 各条件にフレームメタデータ CSV (`frame_metadata.csv`) を保存する
- F-6.5: 条件完了ごとにサマリー CSV へ追記する（中断時のリカバリのため、追記モード）

#### F-7: 進捗の可視化

- F-7.1: 48 条件の状態 (`pending` / `capturing` / `done` / `failed` / `cancelled`) をテーブル表示する
- F-7.2: 状態は撮影進行に伴ってリアルタイムに更新される
- F-7.3: 撮影完了後、次の `pending` 条件を自動選択する

### 2.2 非機能要件 (Non-Functional Requirements)

#### NF-1: パフォーマンス

- NF-1.1: ライブビュー表示は 15 fps 以上を維持する
- NF-1.2: 撮影中のフレーム取得は最低 20 fps を維持する
- NF-1.3: 1 フレームの保存は平均 100 ms 以内に完了する

#### NF-2: 信頼性

- NF-2.1: 撮影中に予期せぬ例外が発生しても、それまでに保存したフレームは破棄せずに残す
- NF-2.2: アプリが途中で落ちても、`metadata.csv` から完了済み条件が判別できる
- NF-2.3: 同じ条件を複数回撮影した場合、後の撮影が前の撮影を上書きする
- NF-2.4: `metadata.csv` は追記モードで書き込み、書き込み中のクラッシュで既存行が失われない

#### NF-3: 保守性

- NF-3.1: 実験条件（距離・角度・フレーム数）は `config.py` の編集のみで変更可能
- NF-3.2: カメラ操作は `camera.py` のクラスを通してのみ行い、他モジュールから `pyrealsense2` を直接呼ばない
- NF-3.3: GUI 構築は `gui.py` に閉じ込め、ロジック層は GUI に依存しない
- NF-3.4: 共有データ型（`FrameSet`, `CaptureState`）は `datatypes.py` に集約し、循環依存を避ける

#### NF-4: 再現性

- NF-4.1: セッション情報には実験条件・カメラ情報・深度スケール等の再現に必要な全情報を保存する
- NF-4.2: フレームメタデータには各フレームのカメラ側タイムスタンプを記録する
- NF-4.3: 全ファイルはローカルタイムスタンプで命名する

#### NF-5: 移植性

- NF-5.1: Ubuntu 22.04 + Python 3.10 で動作する
- NF-5.2: 必要な依存パッケージは `requirements.txt` に明示する
- NF-5.3: 環境変数や絶対パスへの依存は最小化する

#### NF-6: ユーザビリティ

- NF-6.1: 主要操作は3ステップ以内のクリックで実行できる
- NF-6.2: エラー発生時は GUI 上にメッセージを表示する
- NF-6.3: 撮影中の進捗は常に視覚的にわかる

#### NF-7: 開発容易性

- NF-7.1: D435 実機がない環境でも GUI 開発が可能なように、`MockCamera` クラスを提供する
- NF-7.2: `--mock` フラグで実機/モックを切り替え可能とする

---

## 3. 技術選定

### 3.1 技術スタック総覧

| 層 | 採用技術 | バージョン |
|----|---------|-----------|
| 言語 | Python | 3.10+ |
| センサー SDK | pyrealsense2 | >=2.55 |
| GUI フレームワーク | Dear PyGui | >=2.0 |
| 数値計算 | NumPy | >=1.24 |
| 画像処理 | OpenCV (cv2) | >=4.8 |
| 保存形式 | NumPy `.npy` + CSV + JSON | - |

### 3.2 選定理由

#### 3.2.1 言語: Python

- pyrealsense2 と Dear PyGui の両方で第一級サポート
- データ解析（次フェーズ）でも同言語が使える
- 卒業論文の `DepthImageNoiser` も Python

#### 3.2.2 センサー SDK: pyrealsense2

- Intel 公式の Python バインディング
- ROS を介さず直接 D435 にアクセスできる
- `rs.align`、Visual Preset 等の機能をフルに使える

#### 3.2.3 GUI フレームワーク: Dear PyGui

検討した代替案と却下理由:

| 候補 | 却下理由 |
|------|---------|
| PyQt6 / PySide6 | 学習コスト高、本ツールの規模に対して過剰 |
| ROS 2 + rqt | ROS 環境が必須、開発オーバーヘッド大 |
| tkinter | リアルタイム画像表示が遅い |

Dear PyGui を選んだ理由:

- immediate mode GUI でリアルタイム画像表示と相性が良い
- 学習コスト低
- Python 単体で完結

#### 3.2.4 保存形式

| 候補 | 採否 | 理由 |
|------|------|------|
| NumPy `.npy` | **採用** | 高速、shape/dtype 保持、無圧縮 |
| 16bit PNG | 却下 | 圧縮で読み書きが遅い |
| ROS bag | 却下 | ROS 環境が必須 |
| HDF5 | 却下 | 1ファイル統合の必要性なし |

### 3.3 依存パッケージ一覧 (`requirements.txt`)

```
pyrealsense2>=2.55
dearpygui>=2.0
numpy>=1.24
opencv-python>=4.8
```

### 3.4 OS と環境前提

- **OS**: Ubuntu 22.04 LTS
- **Python**: 3.10 系
- **udev ルール**: librealsense2 のインストール時に設定される USB アクセス権限が必要
- **USB**: D435 は USB 3.0 接続を推奨

---

## 4. アーキテクチャ

### 4.1 設計方針

**原則1: 責任の分離**
各モジュールは単一の責任を持つ。

**原則2: 依存方向の一方向化**
依存関係は GUI → ロジック → 共有型 の一方向のみ。循環依存を許さない。

**原則3: ステートの局所化**
状態は各モジュール内にカプセル化。スレッド間共有が必要な場合は明示的にロック/キューを使う。

### 4.2 モジュール構成

```
capture/
├── main.py        # エントリポイント（最小、起動のみ）
├── config.py      # 定数定義
├── datatypes.py   # 共有データ型（FrameSet, CaptureState）
├── camera.py      # D435Camera / MockCamera クラス
├── capture.py     # CaptureSession クラス
├── storage.py     # SessionStorage クラス
├── gui.py         # CaptureApp クラス
├── utils.py       # 純関数のユーティリティ
├── requirements.txt
└── README.md
```

**v1.0 からの変更点**: `datatypes.py` を新設し、`FrameSet` と `CaptureState` を集約。これにより `storage.py` が `camera.py` に依存する循環構造を解消。

### 4.3 依存関係図

```
                    main.py
                       │
                       ▼
                    gui.py
                       │
                       ├──────────┬───────────┐
                       ▼          ▼           ▼
                  capture.py  storage.py  utils.py
                       │          │
                       └─────┬────┘
                             ▼
                         camera.py
                             │
                             ▼
                    ┌─ datatypes.py ─┐
                    │   config.py    │
                    └────────────────┘
```

**重要なルール**:

- `config.py` と `datatypes.py` は最下層、何にも依存しない
- `utils.py` は `numpy` と `cv2` のみに依存（純関数）
- `camera.py` は `pyrealsense2`, `datatypes.py`, `config.py` のみに依存
- `storage.py` は `datatypes.py` と `config.py` のみに依存（`camera.py` に依存しない）
- `capture.py` は `camera.py`, `storage.py`, `datatypes.py` に依存
- `gui.py` のみが他のすべてのモジュールを統合する

**禁止事項**:

- `camera.py` から `gui.py` を import しない
- `storage.py` から `camera.py` を import しない（`datatypes.py` 経由で `FrameSet` を取得）
- `config.py` / `datatypes.py` から他のモジュールを import しない

### 4.4 データフロー

#### 4.4.1 ライブビュー時のデータフロー

```
[D435]
   │ rs.frame
   ▼
[D435Camera.get_frame()]
   │ FrameSet
   ▼
[Frame Acquisition Thread (gui.py)]   # 唯一カメラを呼ぶスレッド
   │
   ├─ self._latest_frame = frame      # ライブビュー用（lock）
   │
   └─ if capturing: frame_queue.put(frame)  # 撮影スレッド用
   
[Main Thread (gui.py)]
   │ frame = self._latest_frame
   │ (with lock)
   ▼
[utils.colorize_depth() etc.]
   ▼
[dpg.set_value(texture_tag, ...)]
   ▼
[GUI 表示]
```

**重要**: `pipeline.wait_for_frames()` を呼ぶスレッドは **フレーム取得スレッドのみ**。撮影スレッドはカメラを直接触らず、キュー経由でフレームを受け取る。

#### 4.4.2 撮影時のデータフロー

```
[ユーザーが Start ボタンを押下]
   │
   ▼
[CaptureApp._on_start_capture() (gui.py)]
   │ frame_queue を有効化
   │ CaptureSession を作成
   ▼
[CaptureSession.start() (capture.py)]
   │ バックグラウンドスレッド起動
   ▼
[CaptureSession._run() in thread]
   │
   ├─ Phase 1: Settling (5 秒待機)
   │     │ event_queue.put({"type": "settle_progress", "value": p})
   │
   ├─ Phase 2: Capturing
   │     │ _drain_queue(frame_queue)  # 古いフレームを捨てる
   │     │ for i in range(100):
   │     │     frame = frame_queue.get(timeout=2.0)
   │     │     storage.save_frame(i, frame)
   │     │     event_queue.put({"type": "progress", ...})
   │
   └─ Phase 3: Saving
         │ storage.finish_condition()
         │ event_queue.put({"type": "state", "state": DONE, ...})

[Main Thread]
   │ event_queue を毎フレーム drain
   │ GUI 要素を更新（dpg.set_value 等）
```

**重要**: 撮影スレッドからの GUI 更新コールバックは `event_queue` への push のみ。実際の `dpg.set_value()` 呼び出しはメインスレッドのみが行う。

### 4.5 スレッドモデル

本ツールは以下の3スレッドで動作する。

| スレッド | 役割 | カメラ呼び出し | GUI 呼び出し |
|---------|------|--------------|-------------|
| **メインスレッド** | Dear PyGui レンダリング、ユーザー操作受付 | しない | する（独占）|
| **フレーム取得スレッド** | カメラからフレーム取得、`_latest_frame` 更新、必要に応じて `frame_queue` に push | する（独占）| しない |
| **撮影スレッド** | 撮影フェーズ実行、`frame_queue` から取得して保存 | しない | しない（`event_queue` 経由）|

**スレッド間通信**:

| 共有資源 | 用途 | 同期手段 |
|---------|------|---------|
| `_latest_frame` | フレーム取得スレッド → メインスレッド（ライブビュー） | `threading.Lock` |
| `_frame_queue` | フレーム取得スレッド → 撮影スレッド | `queue.Queue` (maxsize=10) |
| `_event_queue` | 撮影スレッド → メインスレッド（GUI 更新） | `queue.Queue` |
| `_cancel_event` | メインスレッド → 撮影スレッド（キャンセル通知） | `threading.Event` |

**重要な設計ルール**:

1. **カメラ呼び出しはフレーム取得スレッドのみ**: `pipeline.wait_for_frames()` の同時呼び出し競合を避ける
2. **`dpg.set_value()` はメインスレッドのみ**: Dear PyGui のスレッドセーフティ問題を回避
3. **撮影スレッドからの GUI 通知は `event_queue` 経由**: 直接 `dpg.set_value()` を呼ばない

### 4.6 状態管理

#### 4.6.1 アプリ全体の状態

`CaptureApp` インスタンスが保持する主な状態:

| 状態 | 型 | 説明 |
|------|-----|------|
| `_camera` | `D435Camera` or `MockCamera` | カメラインスタンス |
| `_storage` | `SessionStorage` | 保存管理インスタンス |
| `_capture` | `Optional[CaptureSession]` | 現在の撮影セッション |
| `_frame_thread` | `Optional[Thread]` | フレーム取得スレッド |
| `_frame_thread_running` | `bool` | フレーム取得スレッド実行中フラグ |
| `_latest_frame` | `Optional[FrameSet]` | 最新フレーム（ライブビュー用） |
| `_frame_lock` | `threading.Lock` | `_latest_frame` 用ロック |
| `_frame_queue` | `queue.Queue[FrameSet]` | フレーム配信キュー（maxsize=10）|
| `_capturing_active` | `bool` | 撮影スレッドが `frame_queue` を消費中フラグ |
| `_event_queue` | `queue.Queue[dict]` | GUI 更新イベントキュー |
| `_condition_status` | `Dict[(float, int), str]` | 各条件の状態 |
| `_selected_distance` | `float` | GUI で選択中の距離 |
| `_selected_angle` | `int` | GUI で選択中の角度 |

#### 4.6.2 撮影セッションの状態遷移

```
   ┌───────────┐
   │   IDLE    │ ◄── 初期状態
   └─────┬─────┘
         │ start()
         ▼
   ┌───────────┐
   │ SETTLING  │ ◄── 振動収束待ち (5 秒)
   └─────┬─────┘     ※ フレーム取得スレッドは動作中
         │ 5 秒経過
         ▼
   ┌───────────┐
   │CAPTURING  │ ◄── 100 フレーム取得中
   └─────┬─────┘     ※ _drain_queue(frame_queue) してから開始
         │ 100 フレーム完了
         ▼
   ┌───────────┐
   │  SAVING   │ ◄── frame_metadata.csv 書き出し
   └─────┬─────┘
         │ 完了
         ▼
   ┌───────────┐
   │   DONE    │ ◄── 終端状態（成功）
   └───────────┘

   各状態から:
     cancel() → CANCELLED  (終端状態)
     例外発生 → FAILED     (終端状態)
```

### 4.7 拡張ポイント

| 拡張内容 | 主な変更点 |
|---------|-----------|
| 別カメラ機種 | `camera.py` に新クラス追加、`datatypes.py` の `FrameSet` を共有 |
| 別保存形式 | `storage.py` の `SessionStorage` を継承 |
| 別 GUI フレームワーク | `gui.py` を置き換え、ロジック層は不変 |

---

## 5. データ仕様

### 5.1 セッション全体のディレクトリ構造

```
sessions/
└── 2026-04-23_142530/
    ├── session_info.json
    ├── metadata.csv
    ├── z030_theta00/
    │   ├── frame_metadata.csv
    │   ├── depth_00000.npy
    │   ├── ...
    │   ├── color_00000.npy
    │   ├── ...
    │   ├── ir_left_00000.npy
    │   ├── ...
    │   └── ir_right_00099.npy
    ├── z030_theta15/
    └── z100_theta75/
```

**1セッションのデータ容量見積もり**:

| ストリーム | 1フレームのサイズ | 100フレーム | 48条件 |
|-----------|------------------|------------|--------|
| Depth (1280×720, float32) | 3.69 MB | 369 MB | 17.7 GB |
| Color (1280×720, uint8×3) | 2.76 MB | 276 MB | 13.3 GB |
| IR Left (1280×720, uint8) | 0.92 MB | 92 MB | 4.4 GB |
| IR Right (1280×720, uint8) | 0.92 MB | 92 MB | 4.4 GB |
| **合計** | **8.29 MB** | **829 MB** | **39.8 GB** |

→ **1セッションあたり約 40 GB**。SSD 空き容量に注意。

### 5.2 セッション情報 (`session_info.json`)

```json
{
  "session_id": "2026-04-23_142530",
  "started_at": "2026-04-23T14:25:30.123456",
  "base_path": "/home/fujino/workspaces/d435-noise-modeling/sessions/2026-04-23_142530",
  "camera_name": "Intel RealSense D435",
  "camera_serial": "048522071234",
  "camera_firmware": "5.16.0.1",
  "depth_scale": 0.001,
  "visual_preset": 1,
  "depth_resolution": [1280, 720],
  "color_resolution": [1280, 720],
  "ir_resolution": [1280, 720],
  "fps": 30,
  "frames_per_condition": 100
}
```

### 5.3 全条件サマリー (`metadata.csv`)

セッション内で完了した条件のサマリー。**追記モード（`mode='a'`）で書き込み**、ファイル新規作成時のみヘッダ行を書く。

```csv
distance_m,angle_deg,dirname,num_frames,started_at,finished_at
0.3,0,z030_theta00,100,2026-04-23T14:25:35.000000,2026-04-23T14:25:48.500000
0.3,15,z030_theta15,100,2026-04-23T14:26:10.000000,2026-04-23T14:26:23.500000
...
```

**v1.0 からの変更点**: 上書き方式から追記方式へ変更。書き込み中のクラッシュで既存行が失われるリスクを回避。

### 5.4 条件サブディレクトリ命名規則

**フォーマット**: `z<距離×100, 3桁ゼロ埋め>_theta<角度, 2桁ゼロ埋め>`

例: `z050_theta30` (z=0.5 m, θ=30°)

### 5.5 フレームメタデータ (`<condition>/frame_metadata.csv`)

```csv
frame_index,timestamp_ms,frame_number,depth_filename,color_filename,ir_left_filename,ir_right_filename
0,1714016735123.456,1234,depth_00000.npy,color_00000.npy,ir_left_00000.npy,ir_right_00000.npy
...
```

### 5.6 フレームファイル (`*.npy`)

#### 5.6.1 ファイル命名規則

`<stream>_<frame_index, 5桁ゼロ埋め>.npy`

#### 5.6.2 各ストリームの shape と dtype

| ストリーム | shape | dtype | 単位 / 意味 |
|-----------|-------|-------|-------------|
| `depth_*.npy` | `(720, 1280)` | `float32` | m 単位、0 は無効 |
| `color_*.npy` | `(720, 1280, 3)` | `uint8` | RGB |
| `ir_left_*.npy` | `(720, 1280)` | `uint8` | グレースケール |
| `ir_right_*.npy` | `(720, 1280)` | `uint8` | グレースケール |

#### 5.6.3 設計判断: float32 vs uint16

Depth は uint16（2 bytes/pixel）として取得されるが、本ツールは float32（4 bytes/pixel）に変換して保存する。

**判断**: 解析側で `depth_scale` を意識せずに済む利便性を優先。

**トレードオフ**: 容量が2倍になる（1セッションで Depth が約 17.7 GB）。容量が問題になる場合は、解析時に変換する前提で uint16 保存に変更可能。

#### 5.6.4 Depth 画像の無効値の扱い

- 値は **m 単位の float32**
- 無効値は **0.0**（NaN ではない）
- 解析時は `depth > 0` のマスクで有効画素を抽出する

#### 5.6.5 座標系の整列に関する注意

**Depth と Color**: `pyrealsense2.align(rs.stream.color)` により、Depth を Color フレーム座標系に整列済み。`depth[y, x]` の対応する RGB 画素は `color[y, x]`。

**IR と Depth/Color**: **整列されない**。

> **重要な注意**: IR Left / IR Right は Depth / Color とは異なる座標系で取得される。`depth[y, x]` と `ir_left[y, x]` は同じ物理点を指さない。Depth-IR 間でピクセル対応が必要な場合は、カメラの外部パラメータを用いた再投影処理が必要となる。本ツールは IR を「IR画像そのもの」として保存するに留め、Depth/Color との整列は行わない。

### 5.7 解析時のデータ読み込み例

```python
import json
import numpy as np
import pandas as pd
from pathlib import Path

session_dir = Path("sessions/2026-04-23_142530")

with open(session_dir / "session_info.json") as f:
    session_info = json.load(f)

summary = pd.read_csv(session_dir / "metadata.csv")

condition_dir = session_dir / "z050_theta30"
frame_meta = pd.read_csv(condition_dir / "frame_metadata.csv")

depth_frames = np.stack([
    np.load(condition_dir / fn)
    for fn in frame_meta["depth_filename"]
])
# depth_frames.shape == (100, 720, 1280), dtype=float32

# axial noise の計算（時系列標準偏差）
valid_mask = depth_frames > 0
sigma_per_pixel = np.std(
    np.where(valid_mask, depth_frames, np.nan),
    axis=0
)
```

---

## 6. 実験条件

### 6.1 実験条件の全体像

| 軸 | 値の範囲 | 刻み | 点数 |
|----|---------|------|------|
| 距離 z | 0.3 – 1.0 m | 0.1 m | 8 |
| 角度 θ | 0 – 75 deg | 15 deg | 6 |
| **総条件数** | | | **48** |

### 6.2 距離レンジの設計根拠

```python
DISTANCES_M = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
```

- **下限 0.3 m**: D435 の公称最小測距距離
- **植物近傍の中心レンジ 0.5–0.8 m**: 卒業論文の `leaf_target_shot` の撮影距離
- **上限 1.0 m**: 距離² 依存性の確認のため
- **0.1 m 刻み**: 近距離特化のため Fankhauser より細かく設定

### 6.3 角度レンジの設計根拠

```python
ANGLES_DEG = [0, 15, 30, 45, 60, 75]
```

- **0°**: 法線方向（基準条件）
- **45° 以下**: ノイズが緩やかに増大する範囲
- **60°, 75°**: ノイズが急増する範囲（植物の葉観察で重要）
- **15° 刻み**: Fankhauser と同一

**90°近傍を含めない理由**: モデル式が発散する、有効投影面積が不足する。

### 6.4 1条件あたりのフレーム数

```python
FRAMES_PER_CONDITION = 100
```

Fankhauser (2015) と同一。標準偏差推定誤差は約 14% で十分実用的。

### 6.5 振動収束待ち時間

```python
SETTLE_TIME_SEC = 5.0
```

- 三脚の典型的な減衰時定数（< 1 秒）に対する十分なマージン
- 全体の撮影時間との適切なバランス

### 6.6 環境条件

#### 6.6.1 ウォームアップ

撮影開始の **20 分以上前** に D435 を起動。

#### 6.6.2 照明条件

- 室内、直射日光なし
- 天井蛍光灯または LED 照明のみ

#### 6.6.3 ターゲットの配置

- 中心がカメラ画像中心に写る
- カメラ光軸とターゲット中心の高さを揃える
- 背景・反射に注意

#### 6.6.4 距離・角度の精度

- 距離: ±5 mm 以内
- 角度: ±2° 以内

### 6.7 撮影セッションの推奨手順

```
1. 機材セットアップ (15 分)
2. ウォームアップ完了確認 (1 分)
3. アプリ起動・新セッション作成 (1 分)
4. 撮影 (約 10–15 分)
5. データ確認 (5 分)
```

### 6.8 撮影時間の見積もり

| 段階 | 時間 |
|------|------|
| Settling | 5 秒 |
| Capture (100 フレーム) | 約 3.3 秒 |
| Saving | 約 0.5 秒 |
| ターゲット移動 | 約 10 秒 |
| **1 条件あたり** | **約 19 秒** |
| **48 条件合計** | **約 15 分** |

---

## 7. GUI 仕様

### 7.1 ウィンドウ全体のレイアウト

```
┌─────────────────────────────────────────────────────────────────────────────┐
│ [Top Bar]                                                                    │
│ [Connect Camera] [New Session]  Session: 2026-04-23_142530    FPS: 28.5     │
├─────────────────────────────────────────────────────────────────────────────┤
│ ┌────────────────┐  ┌──────────────────────────────────────────────────┐   │
│ │ Conditions     │  │ Live Preview (Depth | Color | IR Left | IR Right)│   │
│ │ (48 total)     │  │  ┌──────────────┐  ┌──────────────┐             │   │
│ │ z[m]│θ[°]│Stat │  │  │  Depth       │  │  Color       │             │   │
│ │ 0.3 │ 0  │done │  │  │  + ROI box   │  │              │             │   │
│ │  ...           │  │  └──────────────┘  └──────────────┘             │   │
│ │                │  │  ┌──────────────┐  ┌──────────────┐             │   │
│ │                │  │  │  IR Left     │  │  IR Right    │             │   │
│ │                │  │  └──────────────┘  └──────────────┘             │   │
│ └────────────────┘  └──────────────────────────────────────────────────┘   │
├─────────────────────────────────────────────────────────────────────────────┤
│ [Bottom Bar]                                                                 │
│ Distance [m]: [0.3 ▼]  Angle [°]: [30 ▼]  [Start Capture]  [Cancel]         │
│ Status: [capturing] Capturing 100 frames                                     │
│ ████████████████████░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░  47%                     │
│ 47 / 100 frames                                                              │
└─────────────────────────────────────────────────────────────────────────────┘
```

**ウィンドウサイズ**: 1600 × 1000 px

### 7.2 上部バー

#### 7.2.1 構成要素

| 要素 | 種類 | 動作 |
|------|------|------|
| `Connect Camera` ボタン | Button | カメラに接続 |
| `New Session` ボタン | Button | 新しいセッションを開始 |
| Session ラベル | Text | 現在のセッションID |
| FPS ラベル | Text | ライブビューの実測 FPS |

#### 7.2.2 状態遷移

| アプリ状態 | Connect Camera | New Session | Start Capture |
|-----------|---------------|-------------|---------------|
| 起動直後 | 有効 | 無効 | 無効 |
| カメラ接続後 | 無効 | 有効 | 無効 |
| セッション作成後 | 無効 | 有効 | 有効 |
| 撮影中 | 無効 | 有効 | 無効 |
| 撮影完了後 | 無効 | 有効 | 有効 |

### 7.3 左ペイン: 条件一覧テーブル

48 行のテーブル（`pending` / `capturing` / `done` / `failed` / `cancelled`）。縦スクロール可能。

### 7.4 中央ペイン: ライブビュー (2×2)

#### 7.4.1 表示内容

| 位置 | 内容 | サイズ |
|------|------|--------|
| 左上 | Depth (JET + ROI 矩形) | 640×360 px |
| 右上 | Color (RGB) | 640×360 px |
| 左下 | IR Left | 640×360 px |
| 右下 | IR Right | 640×360 px |

#### 7.4.2 Depth の可視化

- カラーマップ: JET
- 範囲: 0.2–1.5 m
- 無効値: 黒

#### 7.4.3 ROI 矩形の重畳

- Depth ビュー上に黄色（255, 255, 0）で描画
- 線幅: 2 px
- サイズは `get_central_roi_size(distance_m)` で決定

> **注**: ここで表示する ROI サイズは GUI プレビュー用のガイドであり、解析時に axial noise を抽出する際の実際の ROI サイズとは独立。解析側は別途、ターゲット平面の物理サイズとカメラ内部パラメータから ROI を再決定する。

### 7.5 下部バー: 撮影コントロール

| 要素 | 種類 | 動作 |
|------|------|------|
| Distance コンボ | Combo | 8 候補から選択 |
| Angle コンボ | Combo | 6 候補から選択 |
| Start Capture | Button | 撮影開始 |
| Cancel | Button | 撮影中断 |
| Status テキスト | Text | 状態メッセージ |
| 進捗バー | Progress Bar | 0.0 – 1.0 |
| 進捗ラベル | Text | "47 / 100 frames" |

### 7.6 進捗の表現

| フェーズ | 進捗バー | 進捗ラベル | ステータス |
|---------|---------|----------|-----------|
| Settling | 0→1 滑らか | "Settling... 60%" | "[settling] Settling for 5s" |
| Capturing | 0→1 フレーム比 | "47 / 100 frames" | "[capturing] Capturing 100 frames" |
| Saving | 1.0 維持 | "100 / 100 frames" | "[saving] Finalizing condition" |
| Done | 1.0 維持 | - | "[done] Captured N/100 frames" |
| Failed | 失敗時の値 | - | "[failed] <reason>" |

### 7.7 エラー表示

ステータステキスト + ターミナルログ。ポップアップは使わない。

### 7.8 フォントと多言語対応

- 基本は英語表記
- Noto Sans CJK が利用可能ならロード（任意）

---

## 8. 各モジュールの詳細仕様

### 8.1 `config.py`

#### 8.1.1 責任

実験条件、カメラ設定、GUI 設定の全定数を集約する。

#### 8.1.2 提供する定数

```python
# カメラ設定
DEPTH_WIDTH: int = 1280
DEPTH_HEIGHT: int = 720
DEPTH_FPS: int = 30
COLOR_WIDTH: int = 1280
COLOR_HEIGHT: int = 720
COLOR_FPS: int = 30
IR_WIDTH: int = 1280
IR_HEIGHT: int = 720
IR_FPS: int = 30
VISUAL_PRESET: int = 1   # Default
DEFAULT_DEPTH_SCALE: float = 0.001

# 実験条件
DISTANCES_M: List[float] = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
ANGLES_DEG: List[int] = [0, 15, 30, 45, 60, 75]
FRAMES_PER_CONDITION: int = 100
SETTLE_TIME_SEC: float = 5.0

# キュー設定
FRAME_QUEUE_MAXSIZE: int = 10  # フレーム配信キューのサイズ

# 保存設定
SESSION_BASE_DIR: str = "./sessions"

# GUI 設定
WINDOW_WIDTH: int = 1600
WINDOW_HEIGHT: int = 1000
PREVIEW_SCALE: float = 0.5
PREVIEW_WIDTH: int = 640
PREVIEW_HEIGHT: int = 360
DEPTH_VIS_MIN_M: float = 0.2
DEPTH_VIS_MAX_M: float = 1.5
```

#### 8.1.3 提供する関数

```python
def get_central_roi_size(distance_m: float) -> Tuple[int, int]:
    """
    距離に応じた中央 ROI のサイズ (width_px, height_px) を返す。
    
    注: GUI プレビュー用のガイドであり、解析時の ROI とは独立。
    """
    # 0.3-0.4 m: (200, 200)
    # 0.4-0.6 m: (150, 150)
    # 0.6-0.8 m: (100, 100)
    # 0.8 m以上: (80, 80)

def condition_dirname(distance_m: float, angle_deg: int) -> str:
    """条件サブディレクトリ名を返す。例: 'z030_theta00'"""
```

#### 8.1.4 制約

- 何も import しない（標準ライブラリの `typing` のみ）
- 副作用を持たない

### 8.2 `datatypes.py`

#### 8.2.1 責任

複数モジュール間で共有されるデータ型を集約する。循環依存を避けるための共有層。

#### 8.2.2 提供するデータ型

```python
from dataclasses import dataclass
from enum import Enum
from typing import Any
import numpy as np


@dataclass
class FrameSet:
    """1フレーム分の全ストリームデータ"""
    depth_m: np.ndarray         # (H, W) float32, m単位, 0は無効
    color_rgb: np.ndarray       # (H, W, 3) uint8, RGB
    ir_left: np.ndarray         # (H, W) uint8, グレースケール
    ir_right: np.ndarray        # (H, W) uint8, グレースケール
    timestamp_ms: float         # カメラタイムスタンプ
    frame_number: int           # シーケンス番号


class CaptureState(Enum):
    IDLE = "idle"
    SETTLING = "settling"
    CAPTURING = "capturing"
    SAVING = "saving"
    DONE = "done"
    FAILED = "failed"
    CANCELLED = "cancelled"
```

#### 8.2.3 制約

- `numpy` のみに依存
- 副作用を持たない
- 他のモジュールから import される側で、何も import しない

### 8.3 `utils.py`

#### 8.3.1 責任

画像変換と描画の純関数を提供する。

#### 8.3.2 提供する関数

```python
def colorize_depth(depth_m: np.ndarray, min_m: float = 0.2, max_m: float = 1.5) -> np.ndarray:
    """深度画像 (H, W) float32 を JET カラーマップ画像 (H, W, 3) uint8 RGB に変換"""

def gray_to_rgb(gray: np.ndarray) -> np.ndarray:
    """グレースケール画像 (H, W) uint8/uint16 を RGB (H, W, 3) uint8 に変換"""

def resize_for_preview(img: np.ndarray, target_w: int, target_h: int) -> np.ndarray:
    """画像をリサイズ。INTER_AREA 補間"""

def to_dpg_texture(img_rgb: np.ndarray) -> np.ndarray:
    """RGB 画像を Dear PyGui のテクスチャ形式 (float32 RGBA, 0-1 正規化) に変換"""

def draw_roi_rect(img_rgb: np.ndarray, center_xy: Tuple[int, int], size_wh: Tuple[int, int],
                  color: Tuple[int, int, int] = (255, 255, 0), thickness: int = 2) -> np.ndarray:
    """画像に ROI 矩形を描画して返す（破壊的）"""

def compute_image_center(width: int, height: int) -> Tuple[int, int]:
    """画像中心の座標 (cx, cy) を返す"""
```

#### 8.3.3 依存

- `numpy`
- `cv2`
- `typing`

### 8.4 `camera.py`

#### 8.4.1 責任

`pyrealsense2` をラップした `D435Camera` と、テスト用の `MockCamera` を提供する。
両者は同じインターフェースを持つ。

#### 8.4.2 共通インターフェース

```python
class CameraInterface(Protocol):
    def start(self) -> bool: ...
    def stop(self) -> None: ...
    def is_running(self) -> bool: ...
    def get_depth_scale(self) -> float: ...
    def get_device_info(self) -> dict: ...
    def get_frame(self, timeout_ms: int = 5000) -> Optional[FrameSet]: ...
```

実装上は Protocol を厳密に定義しなくてもよいが、`D435Camera` と `MockCamera` は必ずこのメソッドを持つ。

#### 8.4.3 `D435Camera` クラス

```python
class D435Camera:
    """RealSense D435 のラッパー"""
    
    def __init__(self) -> None: ...
    
    def start(self) -> bool:
        """
        パイプラインを開始する。
        - rs.config でストリーム有効化
        - rs.pipeline.start()
        - depth_sensor.set_option(visual_preset, 1)
        - depth_sensor.set_option(emitter_enabled, 1)
        - depth_sensor.set_option(enable_auto_exposure, 1)
        - 深度スケールとデバイス情報を取得
        Returns: 成功時 True
        """
    
    def stop(self) -> None: ...
    def is_running(self) -> bool: ...
    def get_depth_scale(self) -> float: ...
    def get_device_info(self) -> dict: ...
    
    def get_frame(self, timeout_ms: int = 5000) -> Optional[FrameSet]:
        """
        1フレーム取得する。
        - pipeline.wait_for_frames(timeout_ms)
        - rs.align(rs.stream.color)
        - 各ストリームを np.asarray で NumPy 配列化
        - Depth は float32 m単位に変換
        Returns: 成功時 FrameSet
        """
```

#### 8.4.4 `MockCamera` クラス（テスト用）

```python
class MockCamera:
    """
    D435Camera と同じインターフェースを持つテスト用カメラ。
    合成フレーム（ノイズを乗せた一定深度）を返す。
    """
    
    def __init__(self) -> None:
        self._is_running = False
        self._frame_counter = 0
    
    def start(self) -> bool:
        self._is_running = True
        return True
    
    def stop(self) -> None:
        self._is_running = False
    
    def is_running(self) -> bool:
        return self._is_running
    
    def get_depth_scale(self) -> float:
        return 0.001
    
    def get_device_info(self) -> dict:
        return {
            "name": "Mock D435",
            "serial": "MOCK000000",
            "firmware": "0.0.0-mock",
        }
    
    def get_frame(self, timeout_ms: int = 5000) -> Optional[FrameSet]:
        """
        合成フレームを返す。30 fps を模擬するため、必要なら time.sleep(1/30) を入れる。
        - depth: 0.5 m + 小さなガウスノイズ
        - color: 中間グレー
        - ir_left, ir_right: 中間輝度
        """
        time.sleep(1.0 / 30.0)  # 30 fps を模擬
        self._frame_counter += 1
        h, w = 720, 1280
        depth = np.full((h, w), 0.5, dtype=np.float32)
        depth += np.random.randn(h, w).astype(np.float32) * 0.002
        color = np.full((h, w, 3), 128, dtype=np.uint8)
        ir_l = np.full((h, w), 128, dtype=np.uint8)
        ir_r = np.full((h, w), 128, dtype=np.uint8)
        return FrameSet(
            depth_m=depth,
            color_rgb=color,
            ir_left=ir_l,
            ir_right=ir_r,
            timestamp_ms=time.time() * 1000,
            frame_number=self._frame_counter,
        )
```

#### 8.4.5 重要な実装詳細

- **align の対象**: Depth → Color (`rs.align(rs.stream.color)`)
- **IR ストリームのインデックス**: Left=1, Right=2
- **IR は align しない**
- **エラーハンドリング**: 例外は内部でキャッチ、`False` または `None` を返す

#### 8.4.6 依存

- `pyrealsense2`
- `numpy`
- `time`
- `datatypes.py` (`FrameSet`)
- `config.py`

### 8.5 `storage.py`

#### 8.5.1 責任

セッション管理とフレーム保存。

#### 8.5.2 提供するデータクラス

```python
@dataclass
class SessionInfo:
    session_id: str
    started_at: str
    base_path: str
    camera_name: str
    camera_serial: str
    camera_firmware: str
    depth_scale: float
    visual_preset: int
    depth_resolution: List[int]
    color_resolution: List[int]
    ir_resolution: List[int]
    fps: int
    frames_per_condition: int


@dataclass
class FrameMetadata:
    frame_index: int
    timestamp_ms: float
    frame_number: int
    depth_filename: str
    color_filename: str
    ir_left_filename: str
    ir_right_filename: str
```

#### 8.5.3 提供するクラス

```python
class SessionStorage:
    def __init__(self) -> None: ...
    
    def create_session(self, camera_info: dict, depth_scale: float) -> str:
        """
        新しいセッションを開始。
        - sessions/<timestamp>/ を作成
        - session_info.json を保存
        - metadata.csv にヘッダ行を書き出し（追記モード対応の準備）
        Returns: session_id
        """
    
    def get_session_dir(self) -> Optional[Path]: ...
    
    def start_condition(self, distance_m: float, angle_deg: int) -> bool:
        """条件サブディレクトリを作成、内部状態を初期化"""
    
    def save_frame(self, frame_index: int, frame_set: FrameSet) -> bool:
        """
        フレームを .npy で保存。
        - depth_<index>.npy など4ファイル
        - FrameMetadata を内部リストに追加
        """
    
    def finish_condition(self) -> bool:
        """
        条件終了処理。
        - frame_metadata.csv を書き出し
        - metadata.csv に1行を追記
        """
    
    def get_completed_conditions(self) -> List[Dict]:
        """完了条件のリストを返す"""
```

#### 8.5.4 重要な実装詳細

- **`metadata.csv` は追記モード**: `create_session()` でヘッダ行を書く。`finish_condition()` では `mode='a'` で1行追記。書き込み中のクラッシュで既存行が失われない
- **ファイル名の0埋め**: 5桁
- **エラーハンドリング**: 例外を内部でキャッチ、bool で成否を返す

#### 8.5.5 依存

- `pathlib.Path`
- `json`, `csv`
- `datetime`
- `numpy`
- `dataclasses`
- `datatypes.py` (`FrameSet`)
- `config.py`

**v1.0 からの変更点**: `camera.py` への依存を削除。`FrameSet` は `datatypes.py` から import する。

### 8.6 `capture.py`

#### 8.6.1 責任

撮影フェーズ（Settling → Capturing → Saving）の管理。
**重要**: 自分ではカメラを呼ばず、メインスレッド側の `frame_queue` から取得する。

#### 8.6.2 提供するクラス

```python
class CaptureSession:
    """1条件分の撮影セッション"""
    
    def __init__(
        self,
        storage: SessionStorage,
        frame_queue: queue.Queue,         # メインスレッドが提供
        event_queue: queue.Queue,         # GUI 更新用
        cancel_event: threading.Event,    # キャンセル通知用
    ) -> None:
        """
        Args:
            storage: SessionStorage インスタンス
            frame_queue: フレーム配信キュー（メインスレッドが push、撮影スレッドが pop）
            event_queue: GUI 更新イベントキュー（撮影スレッドが push、メインスレッドが pop）
            cancel_event: キャンセル通知（メインスレッドが set、撮影スレッドが check）
        """
    
    def get_state(self) -> CaptureState: ...
    def is_running(self) -> bool: ...
    
    def start(self, distance_m: float, angle_deg: int) -> bool:
        """撮影を開始する。バックグラウンドスレッドで動作"""
    
    def wait(self, timeout: Optional[float] = None) -> None:
        """撮影スレッドの終了を待つ"""
```

**v1.0 からの変更点**:
- `camera` 引数を削除（カメラを直接触らない）
- `on_progress` / `on_state` / `on_settle_progress` コールバックを削除（`event_queue` に統合）
- `frame_queue`, `event_queue`, `cancel_event` 引数を追加

#### 8.6.3 内部メソッド `_run()` の振る舞い

```
def _run(self, distance_m, angle_deg):
    1. storage.start_condition(distance_m, angle_deg)
       失敗 → state = FAILED, event_queue.put(...), return
    
    2. Phase 1: Settling
       - state = SETTLING
       - event_queue.put({"type": "state", "state": SETTLING, ...})
       - 5秒のループ:
         - cancel_event チェック → CANCELLED
         - event_queue.put({"type": "settle_progress", "value": p})
       
    3. Phase 2: Capturing
       - state = CAPTURING
       - event_queue.put({"type": "state", "state": CAPTURING, ...})
       - _drain_queue(frame_queue)  # 古いフレームを捨てる
       - 100回ループ:
         - cancel_event チェック → CANCELLED
         - try:
             frame = frame_queue.get(timeout=2.0)
           except Empty:
             failed_count += 1
             if failed_count > 5: FAILED
             continue
         - storage.save_frame(i, frame)
         - event_queue.put({"type": "progress", "current": i+1, "total": 100})
    
    4. Phase 3: Saving
       - state = SAVING
       - event_queue.put({"type": "state", "state": SAVING, ...})
       - storage.finish_condition()
    
    5. 完了
       - state = DONE
       - event_queue.put({"type": "state", "state": DONE, "message": ...})
```

#### 8.6.4 イベントメッセージ形式

`event_queue` に push されるメッセージは dict 形式:

```python
{"type": "state", "state": CaptureState.DONE, "message": "Captured 100/100 frames"}
{"type": "progress", "current": 47, "total": 100}
{"type": "settle_progress", "value": 0.6}
```

メインスレッドはこれを受け取って `dpg.set_value()` を呼ぶ。

#### 8.6.5 `_drain_queue()` 補助関数

`queue.Queue` は標準で `clear()` メソッドを持たないため、`capture.py` 内に補助関数として定義する。`_run()` 擬似コード内の「`_drain_queue(frame_queue)`」はこの関数を指す。

```python
def _drain_queue(q: queue.Queue) -> None:
    """キューを空にする（古いフレームを捨てる）"""
    while True:
        try:
            q.get_nowait()
        except queue.Empty:
            break
```

#### 8.6.6 スレッドセーフティ

- `_state` は `threading.Lock` で保護
- `cancel_event` は `threading.Event`
- `event_queue` / `frame_queue` は `queue.Queue`（スレッドセーフ）

#### 8.6.7 依存

- `threading`, `time`, `queue`
- `datatypes.py` (`CaptureState`, `FrameSet`)
- `storage.py` (`SessionStorage`)
- `config.py`

### 8.7 `gui.py`

#### 8.7.1 責任

Dear PyGui を用いた UI 構築。フレーム取得スレッドの管理。
**重要**: `dpg.set_value()` などの GUI 操作はすべてメインスレッドのみが行う。

#### 8.7.2 提供するクラス

```python
class CaptureApp:
    """Dear PyGui のメインアプリケーション"""
    
    def __init__(self, use_mock: bool = False) -> None:
        """
        Args:
            use_mock: True なら MockCamera を使用、False なら D435Camera
        """
    
    def setup(self) -> None: ...
    def run(self) -> None: ...
    def shutdown(self) -> None: ...
```

#### 8.7.3 主要な内部メソッド

| メソッド | 役割 |
|---------|------|
| `_register_textures()` | 4テクスチャを登録 |
| `_build_top_bar()` | 上部バー構築 |
| `_build_left_pane()` | 条件一覧テーブル構築 |
| `_build_center_pane()` | ライブビュー構築 |
| `_build_bottom_bar()` | 撮影コントロール構築 |
| `_on_connect_camera()` | カメラ接続コールバック |
| `_on_new_session()` | New Session コールバック |
| `_on_distance_changed()` | 距離コンボのコールバック |
| `_on_angle_changed()` | 角度コンボのコールバック |
| `_on_start_capture()` | Start Capture コールバック |
| `_on_cancel_capture()` | Cancel コールバック |
| `_auto_advance_condition()` | 次の条件へ自動進行 |
| `_start_frame_thread()` | フレーム取得スレッド起動 |
| `_frame_loop()` | フレーム取得バックグラウンドループ |
| `_update_live_textures()` | 最新フレームをテクスチャに反映 |
| `_drain_event_queue()` | イベントキューを処理して GUI 更新 |
| `_set_status()` | ステータステキスト更新 |

#### 8.7.4 フレーム取得スレッド `_frame_loop()`

```
def _frame_loop(self):
    while self._frame_thread_running:
        frame = self._camera.get_frame(timeout_ms=500)
        if frame is None:
            time.sleep(0.01)
            continue
        
        # ライブビュー用に保存
        with self._frame_lock:
            self._latest_frame = frame
        
        # 撮影中なら撮影スレッドにも配信
        if self._capturing_active:
            try:
                self._frame_queue.put_nowait(frame)
            except queue.Full:
                # キュー満杯: 古いフレームを捨てる
                try:
                    self._frame_queue.get_nowait()
                    self._frame_queue.put_nowait(frame)
                except queue.Empty:
                    pass
        
        # FPS 計測
        ...
```

#### 8.7.5 メインループ

```
def run(self):
    dpg.show_viewport()
    while dpg.is_dearpygui_running():
        self._update_live_textures()  # _latest_frame をテクスチャ化
        self._drain_event_queue()     # event_queue から GUI 更新
        dpg.render_dearpygui_frame()
    self.shutdown()
```

#### 8.7.6 `_drain_event_queue()` の振る舞い

```
def _drain_event_queue(self):
    while True:
        try:
            event = self._event_queue.get_nowait()
        except queue.Empty:
            break
        
        if event["type"] == "state":
            self._handle_state_event(event["state"], event["message"])
        elif event["type"] == "progress":
            self._update_progress(event["current"], event["total"])
        elif event["type"] == "settle_progress":
            self._update_settle_progress(event["value"])
```

これらのハンドラは `dpg.set_value()` を呼ぶが、メインスレッドからのみ呼ばれるので安全。

#### 8.7.7 撮影開始時の振る舞い

```
def _on_start_capture(self):
    # 1. frame_queue を有効化
    self._capturing_active = True
    
    # 2. CaptureSession を作成
    self._capture = CaptureSession(
        storage=self._storage,
        frame_queue=self._frame_queue,
        event_queue=self._event_queue,
        cancel_event=self._cancel_event,
    )
    self._cancel_event.clear()
    
    # 3. 撮影開始
    self._capture.start(self._selected_distance, self._selected_angle)
    
    # ボタン状態更新
    ...
```

撮影終了時（DONE/FAILED/CANCELLED イベント受信時）に `self._capturing_active = False` に戻す。

#### 8.7.8 GUI 要素のタグ命名規則

```python
class CaptureApp:
    TAG_DEPTH_TEX = "depth_texture"
    TAG_COLOR_TEX = "color_texture"
    TAG_IR_L_TEX = "ir_left_texture"
    TAG_IR_R_TEX = "ir_right_texture"
    TAG_STATUS_TEXT = "status_text"
    TAG_PROGRESS_BAR = "progress_bar"
    TAG_PROGRESS_LABEL = "progress_label"
    TAG_CONDITION_TABLE = "condition_table"
    TAG_DISTANCE_INPUT = "distance_input"
    TAG_ANGLE_INPUT = "angle_input"
    TAG_START_BUTTON = "start_button"
    TAG_CANCEL_BUTTON = "cancel_button"
    TAG_SESSION_LABEL = "session_label"
    TAG_FPS_LABEL = "fps_label"
```

#### 8.7.9 依存

- `dearpygui.dearpygui`
- `numpy`, `threading`, `time`, `queue`
- `camera.py` (`D435Camera`, `MockCamera`)
- `capture.py` (`CaptureSession`)
- `storage.py` (`SessionStorage`)
- `datatypes.py` (`FrameSet`, `CaptureState`)
- `config.py`, `utils.py`

### 8.8 `main.py`

#### 8.8.1 責任

エントリポイント。コマンドライン引数の処理と CaptureApp の起動。

#### 8.8.2 実装

```python
import argparse
from gui import CaptureApp


def main():
    parser = argparse.ArgumentParser(
        description="D435 Noise Modeling - Capture Tool"
    )
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Use mock camera (for development without D435 hardware)"
    )
    args = parser.parse_args()
    
    app = CaptureApp(use_mock=args.mock)
    app.setup()
    app.run()


if __name__ == "__main__":
    main()
```

#### 8.8.3 制約

- 最小限のコードのみ
- ロジックを書かない

---

## 9. エラーハンドリング方針

### 9.1 基本方針

**原則1: ツールは死なせない**
**原則2: データを残す**
**原則3: ユーザーに伝える**
**原則4: ログを残す**

### 9.2 エラーの分類

| 分類 | 例 | 対応方針 |
|------|-----|---------|
| **回復可能** | フレーム取得の単発失敗 | リトライ、継続 |
| **条件単位の失敗** | 5 回連続失敗、保存失敗 | `failed` 状態に遷移 |
| **セッション単位の失敗** | カメラ切断 | セッション中断、再接続要求 |
| **致命的エラー** | 設定不正、メモリ不足 | アプリ終了 |

### 9.3 各モジュールのエラーハンドリング

#### 9.3.1 `camera.py`

**`D435Camera.start()`**

| エラー | 対応 |
|--------|------|
| デバイス未接続 | キャッチ、`False` 返却、ログ |
| ストリーム設定失敗 | キャッチ、cleanup、`False` 返却 |
| プリセット設定失敗 | 警告ログ、継続 |

**`D435Camera.get_frame()`**

| エラー | 対応 |
|--------|------|
| タイムアウト | キャッチ、`None` 返却 |
| Depth フレーム欠損 | `None` 返却 |
| IR フレーム欠損 | ゼロ配列で代替 |

#### 9.3.2 `storage.py`

例外は内部でキャッチ、bool で成否を返す。`metadata.csv` の追記失敗は警告のみ（既存行は影響を受けない）。

#### 9.3.3 `capture.py`

**`CaptureSession._run()`**

| 段階 | エラー | 対応 |
|------|--------|------|
| `start_condition()` 失敗 | | FAILED、event 通知、return |
| Settling 中のキャンセル | | CANCELLED、event 通知、return |
| `frame_queue.get()` タイムアウト | | failed_count++、5回で FAILED |
| `save_frame()` 失敗 | | FAILED、event 通知、return |
| Capturing 中のキャンセル | | CANCELLED、event 通知、return |
| `finish_condition()` 失敗 | | FAILED、event 通知、return |
| 想定外の例外 | | FAILED、ログ、return |

#### 9.3.4 `gui.py`

| イベント | エラー | 対応 |
|---------|--------|------|
| Connect Camera 失敗 | | ステータス表示 |
| New Session 失敗 | | ステータス表示 |
| Start Capture 失敗 | | ステータス表示 |
| フレーム取得スレッドの例外 | | ログのみ、スレッド継続 |

### 9.4 ユーザーへのエラー通知

ステータステキスト形式:

```
Status: [<state>] <message>
```

例:
- `Status: [done] Captured 100/100 frames`
- `Status: [failed] Save failed at frame 47`

### 9.5 ログ出力

形式: `[<module>] <message>`

第1版ではターミナル出力（`print`）のみ。

### 9.6 復旧戦略

#### 9.6.1 撮影失敗からの復旧

1. ステータスメッセージを確認
2. 同じ条件で再度 Start Capture（前回のファイルは上書き）

#### 9.6.2 アプリクラッシュからの復旧

1. アプリ再起動
2. New Session で**新しい**セッションを作る（既存セッションへの追記はしない）
3. `metadata.csv` から完了条件を確認し、未完了分のみ別途撮影

#### 9.6.3 カメラ切断からの復旧

1. USB ケーブル接続確認
2. アプリ再起動

### 9.7 既知の制約

- 既存セッションへの追記: 不可（New Session は常に新規作成）
- 完了条件の自動スキップ: しない
- カメラの動的再接続: 不可
- 複数カメラの同時使用: 1台のみ
- ネットワーク経由の保存: 不可

---

## 10. 実装ステップ

### 10.1 この章の目的

設計書を読んだ Claude Code が **どの順序で実装を進めるべきか** を指示する。

### 10.2 実装フェーズ全体像

| Phase | 内容 | 想定工数 |
|-------|------|---------|
| **Phase 0** | 環境準備とリポジトリ構造 | 30 分 |
| **Phase 1** | `config.py`, `datatypes.py`, `utils.py`（基盤） | 45 分 |
| **Phase 2** | `camera.py`（D435Camera + MockCamera）| 1.5 時間 |
| **Phase 3** | `storage.py`（保存層） | 1 時間 |
| **Phase 4** | `capture.py`（制御層） | 1 時間 |
| **Phase 5** | `gui.py`（GUI 層） | 2–3 時間 |
| **Phase 6** | `main.py` と統合テスト | 30 分 |
| **合計** | | **約 8 時間** |

### 10.3 Phase 0: 環境準備

#### 10.3.1 実装内容

- `~/workspaces/d435-noise-modeling/capture/` を作成
- `requirements.txt` を作成
- 仮想環境を作成し、依存パッケージをインストール

#### 10.3.2 確認方法

```bash
cd ~/workspaces/d435-noise-modeling/capture
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
python3 -c "import pyrealsense2, dearpygui.dearpygui, numpy, cv2; print('OK')"
```

### 10.4 Phase 1: `config.py`, `datatypes.py`, `utils.py`

#### 10.4.1 実装対象

- `config.py`: 第 8.1 節の仕様通り
- `datatypes.py`: 第 8.2 節の仕様通り（`FrameSet`, `CaptureState`）
- `utils.py`: 第 8.3 節の仕様通り

#### 10.4.2 確認方法

```bash
python3 -c "from config import DISTANCES_M, ANGLES_DEG; print(DISTANCES_M, ANGLES_DEG)"
python3 -c "from datatypes import FrameSet, CaptureState; print(CaptureState.IDLE)"
python3 -c "
import numpy as np
from utils import colorize_depth, gray_to_rgb
depth = np.full((720, 1280), 0.5, dtype=np.float32)
out = colorize_depth(depth)
assert out.shape == (720, 1280, 3) and out.dtype == np.uint8
print('OK')
"
```

#### 10.4.3 完了条件

- 全モジュールがエラーなく import できる
- 関数の戻り値が仕様通り

### 10.5 Phase 2: `camera.py`

#### 10.5.1 実装対象

- `D435Camera` クラス（第 8.4.3 節）
- `MockCamera` クラス（第 8.4.4 節）

#### 10.5.2 確認方法

**Mock の確認**（D435 不要）:

```python
# test_mock_camera.py
from camera import MockCamera

cam = MockCamera()
assert cam.start()
print("Device info:", cam.get_device_info())
print("Depth scale:", cam.get_depth_scale())

frame = cam.get_frame()
assert frame is not None
print(f"Depth shape: {frame.depth_m.shape}")
print(f"Color shape: {frame.color_rgb.shape}")
print(f"IR Left shape: {frame.ir_left.shape}")
cam.stop()
print("OK (Mock)")
```

**実機の確認**（D435 接続済み）:

```python
# test_d435_camera.py
from camera import D435Camera

cam = D435Camera()
assert cam.start(), "Camera start failed"
print("Device info:", cam.get_device_info())
print("Depth scale:", cam.get_depth_scale())

frame = cam.get_frame()
assert frame is not None
print(f"Depth range: {frame.depth_m[frame.depth_m > 0].min():.3f} - {frame.depth_m.max():.3f} m")
cam.stop()
print("OK (D435)")
```

#### 10.5.3 完了条件

- `MockCamera` が D435 不要で動く
- `D435Camera` が実機と動く
- 両者のインターフェースが完全に同一
- 各ストリームの shape と dtype が仕様通り

### 10.6 Phase 3: `storage.py`

#### 10.6.1 実装対象

- `SessionInfo`, `FrameMetadata` データクラス
- `SessionStorage` クラス（第 8.5 節）

#### 10.6.2 確認方法

```python
# test_storage.py
import numpy as np
from datatypes import FrameSet
from storage import SessionStorage

storage = SessionStorage()
info = {"name": "Test D435", "serial": "TEST123", "firmware": "1.0"}
session_id = storage.create_session(info, depth_scale=0.001)
print(f"Session: {session_id}")

storage.start_condition(distance_m=0.5, angle_deg=15)

for i in range(5):
    fs = FrameSet(
        depth_m=np.full((720, 1280), 0.5, dtype=np.float32),
        color_rgb=np.zeros((720, 1280, 3), dtype=np.uint8),
        ir_left=np.zeros((720, 1280), dtype=np.uint8),
        ir_right=np.zeros((720, 1280), dtype=np.uint8),
        timestamp_ms=1000.0 + i * 33.3,
        frame_number=i,
    )
    assert storage.save_frame(i, fs)

storage.finish_condition()

# 検証
session_dir = storage.get_session_dir()
assert (session_dir / "session_info.json").exists()
assert (session_dir / "metadata.csv").exists()
assert (session_dir / "z050_theta15" / "depth_00000.npy").exists()
assert (session_dir / "z050_theta15" / "frame_metadata.csv").exists()

# metadata.csv が追記モードで動くことの確認
storage.start_condition(distance_m=0.5, angle_deg=30)
fs = FrameSet(
    depth_m=np.full((720, 1280), 0.6, dtype=np.float32),
    color_rgb=np.zeros((720, 1280, 3), dtype=np.uint8),
    ir_left=np.zeros((720, 1280), dtype=np.uint8),
    ir_right=np.zeros((720, 1280), dtype=np.uint8),
    timestamp_ms=2000.0,
    frame_number=0,
)
assert storage.save_frame(0, fs)
storage.finish_condition()

# metadata.csv に2行あるはず
import pandas as pd
df = pd.read_csv(session_dir / "metadata.csv")
assert len(df) == 2
print("OK")
```

#### 10.6.3 完了条件

- ディレクトリ構造が仕様通り
- `metadata.csv` が追記モードで動作する
- `.npy` を `np.load` で読み戻せる

### 10.7 Phase 4: `capture.py`

#### 10.7.1 実装対象

- `CaptureSession` クラス（第 8.6 節）
- `_drain_queue()` 補助関数

#### 10.7.2 確認方法

`MockCamera` を使えば D435 不要でテストできる:

```python
# test_capture.py
import threading
import queue
import time
from camera import MockCamera
from storage import SessionStorage
from capture import CaptureSession
from datatypes import CaptureState

# セットアップ
cam = MockCamera()
cam.start()
storage = SessionStorage()
storage.create_session(cam.get_device_info(), cam.get_depth_scale())

frame_queue = queue.Queue(maxsize=10)
event_queue = queue.Queue()
cancel_event = threading.Event()

# フレーム取得スレッド（メインスレッドの代理）
def frame_thread():
    while True:
        frame = cam.get_frame()
        if frame is None:
            break
        try:
            frame_queue.put_nowait(frame)
        except queue.Full:
            frame_queue.get_nowait()
            frame_queue.put_nowait(frame)

ft = threading.Thread(target=frame_thread, daemon=True)
ft.start()

# 撮影
session = CaptureSession(
    storage=storage,
    frame_queue=frame_queue,
    event_queue=event_queue,
    cancel_event=cancel_event,
)
session.start(distance_m=0.5, angle_deg=15)
session.wait(timeout=30)

# イベント確認
events = []
while not event_queue.empty():
    events.append(event_queue.get())

states = [e for e in events if e["type"] == "state"]
state_values = [e["state"] for e in states]
assert CaptureState.DONE in state_values, f"Expected DONE, got {state_values}"
cam.stop()
print("OK")
```

#### 10.7.3 完了条件

- 約 9 秒で完了
- 100 個の `.npy` が保存される
- 状態遷移が正しい順序
- キャンセルテストも実施

### 10.8 Phase 5: `gui.py`

#### 10.8.1 実装対象

- `CaptureApp` クラス（第 8.7 節）

#### 10.8.2 実装サブステップ

`MockCamera` を使えば全て D435 なしで開発可能。

**Step 5-1**: ウィンドウとテクスチャ登録のみ（カメラなしで起動確認）
**Step 5-2**: フレーム取得スレッドとライブビュー（`--mock` で起動確認）
**Step 5-3**: 撮影機能を組み込む（`--mock` で 100 枚撮影確認）
**Step 5-4**: 条件一覧テーブルと自動進行を実装
**Step 5-5**: 実機 D435 で動作確認

#### 10.8.3 確認方法

```bash
# Step 5-1〜5-4 は Mock で確認
python3 main.py --mock

# Step 5-5 は実機で確認
python3 main.py
```

#### 10.8.4 完了条件

- Mock モード/実機モード両方で動く
- 60 秒以上動かしてもクラッシュしない
- 終了時にカメラが正しく切断される
- 撮影中もライブビューが継続する

### 10.9 Phase 6: `main.py` と統合テスト

#### 10.9.1 実装対象

- `main.py`（第 8.8 節）

#### 10.9.2 統合テスト手順

実機 D435 を接続して以下のシナリオを実行する。

**シナリオA: ハッピーパス**
1. `python3 main.py` でアプリ起動
2. Connect Camera → New Session
3. ターゲット配置 → Start Capture
4. 撮影完了確認 → 自動進行確認

**シナリオB: キャンセル**
1. Start Capture → Settling 中に Cancel
2. Start Capture → Capturing 中に Cancel

**シナリオC: 連続撮影**
5 条件分を連続撮影 → metadata.csv に5行記録される

**シナリオD: Mock モード**
`python3 main.py --mock` で全機能を D435 なしで確認

#### 10.9.3 完了条件

- 全シナリオが期待通り動作する
- データが第 5 章のディレクトリ構造で残る

### 10.10 実装時の注意点

#### 10.10.1 import 順序

標準ライブラリ → サードパーティ → 自モジュール の順。

#### 10.10.2 型ヒント

全 public 関数・メソッドに型ヒントを付ける。

#### 10.10.3 docstring

クラス・public メソッドに docstring（Google スタイル）。

#### 10.10.4 エラーハンドリング

第 9 章の方針に従う。

#### 10.10.5 スレッドセーフティ

- `_latest_frame` は `_frame_lock` で保護
- `_state` (CaptureSession) は `_lock` で保護
- `frame_queue`, `event_queue` は `queue.Queue`（標準でスレッドセーフ）
- `cancel_event` は `threading.Event`

#### 10.10.6 タグ命名

Dear PyGui のタグは `CaptureApp` のクラス変数として `TAG_` プレフィックス付きで定義。

#### 10.10.7 不要な依存追加の禁止

`requirements.txt` の4つのみで実装する。

#### 10.10.8 `datatypes.py` という名前について

共有データ型を集約するモジュール名として `types.py` を避けて `datatypes.py` を採用した。理由:

- Python 標準ライブラリに `types` モジュールが存在するため、`from types import FrameSet` のような import は実行環境や `sys.path` 設定次第で標準ライブラリの `types` を参照してしまう恐れがある
- IDE のコード補完やリンターが混乱する場合がある
- 確認用コマンド（例: `python3 -c "from datatypes import FrameSet"`）はカレントディレクトリが `capture/` でないと動作しないが、`datatypes.py` であれば名前衝突の心配がないので意図が明確

import は `from datatypes import FrameSet, CaptureState` の形で行う。

### 10.11 Claude Code への指示テンプレート

```
このリポジトリの docs/capture_tool_design.md を読んでください。
これに基づいて capture/ ディレクトリに撮影ツールを実装します。

実装は第10章「実装ステップ」の Phase 順に進めてください。
各 Phase が完了したら、その Phase の確認方法を実行して動作を確認し、
問題なければ次の Phase に進んでください。

特に重要な設計判断:
- datatypes.py を新設し、FrameSet と CaptureState はここに集約する
- pipeline.wait_for_frames() を呼ぶスレッドは1つだけ（フレーム取得スレッド）
- 撮影スレッドはカメラを直接呼ばず、frame_queue から取得する
- GUI 更新（dpg.set_value 等）はメインスレッドからのみ行う
- 撮影スレッドからの GUI 通知は event_queue 経由
- MockCamera を実装し、--mock フラグで切り替え可能にする
- metadata.csv は追記モード

実装中、設計書の仕様で曖昧な点があれば、その都度質問してください。
勝手に解釈して実装を進めないでください。

それでは、Phase 0 から始めてください。
```

---

## 改訂履歴

| バージョン | 日付 | 変更内容 |
|-----------|------|---------|
| 1.0 | 2026-04-23 | 初版作成 |
| 1.1 | 2026-04-28 | Claude Code レビューを反映:<br>- スレッド競合解消（フレーム取得を1スレッドに集約、frame_queue 経由で撮影スレッドへ配信）<br>- 依存関係矛盾解消（types.py を新設して FrameSet, CaptureState を集約）<br>- GUIスレッドセーフティ対応（event_queue 経由でメインスレッドが GUI 更新）<br>- Settling 中のフレーム鮮度対策（frame_queue.clear() を Capturing 開始時に実行）<br>- IR 座標系の注意書き追加<br>- float32 vs uint16 のトレードオフ明記<br>- MockCamera 追加（--mock フラグ対応）<br>- ROI サイズが GUI プレビュー用ガイドである旨明記<br>- metadata.csv を追記モードに変更 |
| 1.2 | 2026-04-28 | Claude Code 追加レビューを反映:<br>- `types.py` を `datatypes.py` にリネーム（Python 標準ライブラリ `types` との名前衝突を回避）<br>- `_run()` 擬似コード内の `frame_queue.clear()` を `_drain_queue(frame_queue)` に統一（`queue.Queue` には `clear()` がないため、補助関数の使用を明示） |
