# D435 撮影ツール 設計書

**プロジェクト**: d435-noise-modeling
**コンポーネント**: `capture/`
**作成者**: 藤野 大翔
**作成日**: 2026年4月23日
**バージョン**: 1.0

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

つまり本ツールの責任範囲は、**「センサから生データを取得し、解析が再現可能な形でディスクに残すこと」までであり、解析・モデルフィット・Gazebo 統合は含まない**。

### 1.3 ツールの非目的（明示的に含まないもの）

スコープを明確化するため、以下は本ツールの責任外とする。

- ノイズ解析（時系列標準偏差の計算、エッジ検出、回帰フィット）
- 深度画像の事後処理（フィルタリング、補正、変換）
- ROS との統合（rosbag 出力、ROS ノードとしての動作）
- 自動化された測定シーケンス（ターゲット移動の自動制御）
- 画像のリアルタイム保存以外のデータ加工

これらは別ツール・別スクリプトで実施し、本ツールはあくまで「撮影と保存」に責任を限定する。

### 1.4 想定ユーザーと運用前提

- **想定ユーザー**: 藤野大翔（本人）のみ
- **想定運用環境**: 研究PC（Ubuntu 22.04, Python 3.10+）
- **運用形態**: 実験時にローカル起動、終了後はデータをディスクに残す
- **想定運用期間**: M1 の実験期間中（数ヶ月）。長期メンテナンスは想定しない

---

## 2. 要件

### 2.1 機能要件 (Functional Requirements)

ツールが「何をするか」の要件。実装すべき機能を明示する。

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
- F-6.4: 各条件にフレームメタデータ CSV (`frame_metadata.csv`) を保存する: 各フレームのタイムスタンプ等
- F-6.5: 条件完了ごとにサマリー CSV を上書き更新する（中断時のリカバリのため）

#### F-7: 進捗の可視化

- F-7.1: 48 条件の状態 (`pending` / `capturing` / `done` / `failed` / `cancelled`) をテーブル表示する
- F-7.2: 状態は撮影進行に伴ってリアルタイムに更新される
- F-7.3: 撮影完了後、次の `pending` 条件を自動選択する（ユーザーの操作回数を減らすため）

### 2.2 非機能要件 (Non-Functional Requirements)

ツールが「どう振る舞うか」の要件。

#### NF-1: パフォーマンス

- NF-1.1: ライブビュー表示は 15 fps 以上を維持する（ユーザーが滑らかに感じる程度）
- NF-1.2: 撮影中のフレーム取得は最低 20 fps を維持する（30 fps ストリームの 2/3 以上）
- NF-1.3: 1 フレームの保存は平均 100 ms 以内に完了する（30 fps での連続保存に追従できる速度）

#### NF-2: 信頼性

- NF-2.1: 撮影中に予期せぬ例外が発生しても、それまでに保存したフレームは破棄せずに残す
- NF-2.2: アプリが途中で落ちても、`metadata.csv` から完了済み条件が判別できる
- NF-2.3: 同じ条件を複数回撮影した場合、後の撮影が前の撮影を上書きする（警告は表示する）

#### NF-3: 保守性

- NF-3.1: 実験条件（距離・角度・フレーム数）は `config.py` の編集のみで変更可能とする
- NF-3.2: カメラ操作は `camera.py` のクラスを通してのみ行い、他モジュールから `pyrealsense2` を直接呼ばない
- NF-3.3: GUI 構築は `gui.py` に閉じ込め、ロジック層 (`capture.py`, `storage.py`) は GUI に依存しない

#### NF-4: 再現性

- NF-4.1: セッション情報には実験条件・カメラ情報・深度スケール等の再現に必要な全情報を保存する
- NF-4.2: フレームメタデータには各フレームのカメラ側タイムスタンプを記録する
- NF-4.3: 全ファイルは UTC または ローカルタイムスタンプで命名する（衝突回避のため）

#### NF-5: 移植性

- NF-5.1: Ubuntu 22.04 + Python 3.10 で動作する
- NF-5.2: 必要な依存パッケージは `requirements.txt` に明示する
- NF-5.3: 環境変数や絶対パスへの依存は最小化する（`SESSION_BASE_DIR` のみ相対パス指定）

#### NF-6: ユーザビリティ

- NF-6.1: 主要操作（接続、セッション開始、撮影開始）は3ステップ以内のクリックで実行できる
- NF-6.2: エラー発生時は GUI 上にメッセージを表示する（ターミナル出力のみに頼らない）
- NF-6.3: 撮影中の進捗は常に視覚的にわかる（進捗バー + 数値）

---

## 3. 技術選定

### 3.1 技術スタック総覧

| 層 | 採用技術 | バージョン |
|----|---------|-----------|
| 言語 | Python | 3.10+ |
| センサー SDK | pyrealsense2 (Intel RealSense SDK 2.0) | >=2.55 |
| GUI フレームワーク | Dear PyGui | >=2.0 |
| 数値計算 | NumPy | >=1.24 |
| 画像処理 | OpenCV (cv2) | >=4.8 |
| 保存形式 | NumPy `.npy` (バイナリ) + CSV (メタデータ) + JSON (セッション情報) | - |

### 3.2 選定理由

#### 3.2.1 言語: Python

- pyrealsense2 と Dear PyGui の両方で第一級サポート
- データ解析（次フェーズ）でも同言語が使える
- 研究室の他プロジェクトと整合（卒業論文の `DepthImageNoiser` も Python）

却下: C++（pyrealsense2 のC++版もあるが、開発速度を優先して Python を採用）

#### 3.2.2 センサー SDK: pyrealsense2

- Intel 公式の Python バインディング
- ROS を介さず直接 D435 にアクセスできる（本ツールでは ROS 不要）
- `rs.align`、`rs.config`、Visual Preset 等の D435 機能をフルに使える

却下: `realsense-ros` (ROS 経由)。本ツールはスタンドアロン用途であり、ROS のオーバーヘッドが釣り合わない。

#### 3.2.3 GUI フレームワーク: Dear PyGui

検討した代替案と却下理由:

| 候補 | 却下理由 |
|------|---------|
| PyQt6 / PySide6 | 学習コスト高、シグナル/スロットの理解が必要、本ツールの規模に対して過剰 |
| PyQt6 + pyqtgraph | 同上に加え、リアルタイム描画のために pyqtgraph も学ぶ必要 |
| ROS 2 + rqt | ROS 環境が必須、rqt プラグイン開発のオーバーヘッド大 |
| tkinter | リアルタイム画像表示が遅い、見た目が古い |
| Streamlit / Gradio | Web ベースでローカル USB デバイスとの相性が悪い |

Dear PyGui を選んだ積極的理由:

- **immediate mode GUI**: フレームループで「現在の状態」を直接描画するモデル。リアルタイム画像表示と相性が良い
- **学習コスト低**: イベントドリブン GUI に比べて理解が早い
- **Python 単体で完結**: ビルド不要、インストールが pip 1 行
- **テクスチャ更新が高速**: `dpg.set_value(texture_tag, raw_data)` で直接更新可能

#### 3.2.4 数値計算: NumPy

- pyrealsense2 のフレームから `np.asarray` で直接取得できる
- 後段の解析でも同じ配列を使う
- `.npy` は読み書きが高速で、メタデータなしでも shape/dtype を保持

#### 3.2.5 画像処理: OpenCV

- 深度画像のカラーマップ可視化 (`cv2.applyColorMap`)
- リサイズ (`cv2.resize`)
- ROI 矩形描画 (`cv2.rectangle`)
- いずれも軽量で標準的な機能のみ使用。OpenCV の高度な機能（画像認識など）は使わない

#### 3.2.6 保存形式

| 候補 | 採否 | 理由 |
|------|------|------|
| NumPy `.npy` | **採用** | 高速、Python から直接 load/save、shape/dtype 保持、無圧縮 |
| 16bit PNG | 却下 | 圧縮で読み書きが遅い、float32 の保持に追加変換が必要 |
| ROS bag | 却下 | ROS 環境が必須、本ツールはスタンドアロン |
| HDF5 | 却下 | 1ファイルに統合する必要がない、依存追加のメリット薄 |

ただし、**後で rosbag 形式が必要になった場合**は、`.npy` から変換するスクリプトを別途用意すれば対応可能（変換は容易）。

メタデータは CSV (人が読める) と JSON (構造化された情報) を併用。

### 3.3 依存パッケージ一覧 (`requirements.txt`)

```
pyrealsense2>=2.55
dearpygui>=2.0
numpy>=1.24
opencv-python>=4.8
```

**最小構成**を維持する方針。本当に必要なパッケージのみ。

### 3.4 OS と環境前提

- **OS**: Ubuntu 22.04 LTS（研究PCと同じ）
- **Python**: 3.10 系（Ubuntu 22.04 標準）
- **udev ルール**: librealsense2 のインストール時に設定される USB アクセス権限が必要
- **USB**: D435 は USB 3.0 接続を推奨（USB 2.0 では帯域不足で 1280×720@30fps が出ない可能性）

### 3.5 将来的な拡張余地

本ツールは現時点でのスコープに最適化されているが、将来必要になった場合の拡張ポイントを記しておく。

- **ROS 統合**: `camera.py` に rosbag writer を追加すれば、`.npy` と並行して rosbag も出力可能
- **マルチカメラ**: `camera.py` の `D435Camera` を複数インスタンス化する設計に拡張可能
- **クラウド保存**: `storage.py` の `SessionStorage` を継承して S3 等への保存を実装可能
- **遠隔操作**: GUI を REST API に置き換えれば、ヘッドレス運用も可能

これらは「現在は不要だが、設計が将来の拡張を妨げないこと」を保証するための言及であり、実装の対象ではない。

---

## 4. アーキテクチャ

### 4.1 設計方針

本ツールは以下の3原則に基づいて設計する。

**原則1: 責任の分離 (Separation of Concerns)**
各モジュールは単一の責任を持つ。GUI、カメラ操作、撮影制御、データ保存は独立したモジュールとし、互いに直接依存しない。

**原則2: 依存方向の一方向化**
依存関係は GUI → ロジック → 外部ライブラリの一方向のみ。ロジック層は GUI の存在を知らない。これにより、将来 GUI を CLI に置き換えても、ロジック層は再利用できる。

**原則3: ステートの局所化**
状態は可能な限り各モジュール内にカプセル化する。グローバル変数や共有ステートは使わない。スレッド間共有が必要な場合は、明示的にロックを使う。

### 4.2 モジュール構成

```
capture/
├── main.py        # エントリポイント（最小、起動のみ）
├── config.py      # 定数定義（実験条件、解像度、パスなど）
├── camera.py      # D435Camera クラス（pyrealsense2 のラッパー）
├── capture.py     # CaptureSession クラス（撮影フェーズ管理）
├── storage.py     # SessionStorage クラス（ファイル保存）
├── gui.py         # CaptureApp クラス（Dear PyGui の UI 構築）
├── utils.py       # 純関数のユーティリティ（画像変換、ROI描画）
├── requirements.txt
└── README.md
```

### 4.3 依存関係図

各モジュールがどのモジュールに依存するかを示す。矢印は「依存する」を意味する。

```
                    main.py
                       │
                       ▼
                    gui.py ─────────┐
                       │            │
                       ├──────┬─────┤
                       ▼      ▼     ▼
                  capture.py  │  utils.py
                       │      │     │
                       ├──────┤     │
                       ▼      ▼     │
                  camera.py storage.py
                       │      │     │
                       ▼      ▼     ▼
                          config.py
                       │      │
                       ▼      ▼
                  pyrealsense2 (numpy / cv2)
```

**重要なルール**:

- `config.py` は誰からでも参照されるが、何にも依存しない（純粋な定数）
- `utils.py` は `numpy` と `cv2` のみに依存（純関数）
- `camera.py` は `pyrealsense2` と `config.py` のみに依存（GUI を知らない）
- `storage.py` はファイルシステムと `config.py` のみに依存（GUI を知らない）
- `capture.py` は `camera.py` と `storage.py` に依存し、コールバックで GUI に通知する
- `gui.py` のみが他のすべてのモジュールを統合する

**禁止事項**:

- `camera.py` から `gui.py` を import しない
- `storage.py` から `camera.py` を import しない
- `config.py` から他のモジュールを import しない

### 4.4 データフロー

#### 4.4.1 ライブビュー時のデータフロー

```
[D435]
   │ rs.frame
   ▼
[D435Camera.get_frame()]
   │ FrameSet (depth_m, color_rgb, ir_left, ir_right)
   ▼
[Live thread (gui.py)]                # バックグラウンドスレッド
   │ self._latest_frame = frame
   │ (with lock)
   ▼
[Main thread (gui.py)]                 # GUI メインループ
   │ frame = self._latest_frame
   │ (with lock)
   ▼
[utils.colorize_depth() / gray_to_rgb() / resize_for_preview()]
   │ RGB image (preview-sized)
   ▼
[utils.to_dpg_texture()]
   │ float32 RGBA flat array
   ▼
[dpg.set_value(texture_tag, ...)]
   │
   ▼
[GUI 表示]
```

#### 4.4.2 撮影時のデータフロー

```
[ユーザーが Start ボタンを押下]
   │
   ▼
[CaptureApp._on_start_capture() (gui.py)]
   │ CaptureSession を作成
   ▼
[CaptureSession.start() (capture.py)]
   │ バックグラウンドスレッド起動
   ▼
[CaptureSession._run() in thread]
   │
   ├─ Phase 1: Settling (5 秒待機)
   │     │ on_settle_progress(0.0 → 1.0)
   │     │   ────────────────────────────►  [GUI: 進捗バー更新]
   │
   ├─ Phase 2: Capturing (100 frames)
   │     │ for i in range(100):
   │     │     frame = camera.get_frame()
   │     │     storage.save_frame(i, frame)
   │     │     on_progress(i+1, 100)
   │     │   ────────────────────────────►  [GUI: 進捗バー更新]
   │
   └─ Phase 3: Saving (frame_metadata.csv)
         │ storage.finish_condition()
         │ on_state(DONE, ...)
         │   ────────────────────────────►  [GUI: 状態テーブル更新]
```

### 4.5 スレッドモデル

本ツールは以下の3スレッドで動作する。

| スレッド | 役割 | 起動タイミング |
|---------|------|---------------|
| **メインスレッド** | Dear PyGui のレンダリングループ、ユーザー操作受付 | アプリ起動時 |
| **ライブビュースレッド** | カメラからのフレーム取得（ライブビュー用） | カメラ接続成功時 |
| **撮影スレッド** | 撮影フェーズ実行（Settle → Capture → Save） | 撮影開始時のみ |

**スレッド間通信の原則**:

- **メイン ↔ ライブビュー**: `_latest_frame` の共有（`threading.Lock` で保護）
- **メイン ↔ 撮影**: コールバック関数経由（撮影スレッドからメインスレッドの GUI 関数を呼ぶ）
- 共有ミューテーブルステートは最小限に保ち、可能な限りメッセージパッシング的に扱う

**注意**: Dear PyGui は基本的にスレッドセーフだが、`dpg.set_value()` の頻繁な呼び出しはメインスレッドから行うことが望ましい。本設計では:

- 撮影スレッドからのコールバックは「軽量な状態更新」のみ（テキストや進捗バー）
- 重い更新（テクスチャ更新）はメインスレッドの `_update_live_textures()` 内で実施

### 4.6 状態管理

#### 4.6.1 アプリ全体の状態

`CaptureApp` インスタンスが保持する主な状態:

| 状態 | 型 | 説明 |
|------|-----|------|
| `_camera` | `D435Camera` | カメラインスタンス |
| `_storage` | `SessionStorage` | 保存管理インスタンス |
| `_capture` | `Optional[CaptureSession]` | 現在の撮影セッション（撮影中のみ非 None） |
| `_live_thread` | `Optional[Thread]` | ライブビュースレッド |
| `_live_running` | `bool` | ライブビュー実行中フラグ |
| `_latest_frame` | `Optional[FrameSet]` | 最新フレーム（ライブビュー用） |
| `_condition_status` | `Dict[(float, int), str]` | 各条件の状態 |
| `_selected_distance` | `float` | GUI で選択中の距離 |
| `_selected_angle` | `int` | GUI で選択中の角度 |

#### 4.6.2 撮影セッションの状態遷移

`CaptureSession` の状態遷移を `CaptureState` Enum で定義する。

```
   ┌───────────┐
   │   IDLE    │ ◄── 初期状態
   └─────┬─────┘
         │ start()
         ▼
   ┌───────────┐
   │ SETTLING  │ ◄── 振動収束待ち (5 秒)
   └─────┬─────┘
         │ 5 秒経過
         ▼
   ┌───────────┐
   │CAPTURING  │ ◄── 100 フレーム取得中
   └─────┬─────┘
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

将来の機能追加時に、影響範囲を最小化するための拡張ポイント。

| 拡張内容 | 主な変更点 |
|---------|-----------|
| 別カメラ機種への対応 | `camera.py` の `D435Camera` を抽象化（基底クラス追加）|
| 別保存形式（HDF5等） | `storage.py` の `SessionStorage` を継承して新クラス作成 |
| 別 GUI フレームワーク | `gui.py` を置き換え、ロジック層は不変 |
| 自動撮影シーケンス | `capture.py` に `BatchCaptureSession` を追加 |
| 解析機能の組み込み | `analysis/` を別モジュールとして追加（本ツールには含めない）|

---

## 5. データ仕様

### 5.1 セッション全体のディレクトリ構造

```
sessions/
└── 2026-04-23_142530/                  # セッション ID（タイムスタンプ）
    ├── session_info.json               # セッション全体のメタ情報
    ├── metadata.csv                    # 全条件のサマリー
    ├── z030_theta00/                   # 条件サブディレクトリ
    │   ├── frame_metadata.csv          # フレーム単位のメタ情報
    │   ├── depth_00000.npy
    │   ├── depth_00001.npy
    │   ├── ...
    │   ├── depth_00099.npy
    │   ├── color_00000.npy
    │   ├── ...
    │   ├── ir_left_00000.npy
    │   ├── ...
    │   ├── ir_right_00000.npy
    │   └── ...
    ├── z030_theta15/
    ├── z030_theta30/
    ├── ...
    └── z100_theta75/
```

**1セッションのファイル数**:
- 48 条件 × (4 ストリーム × 100 フレーム + 1 メタCSV) = 19,248 ファイル
- セッション直下に 2 ファイル (session_info.json, metadata.csv)
- **合計: 約 19,250 ファイル**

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

セッション全体の不変メタ情報。撮影開始時に1度書き出され、以降は変更されない。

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

**フィールド定義**:

| フィールド | 型 | 説明 |
|-----------|-----|------|
| `session_id` | str | セッション識別子（タイムスタンプ） |
| `started_at` | str (ISO 8601) | セッション開始時刻 |
| `base_path` | str | セッションディレクトリの絶対パス |
| `camera_name` | str | `pyrealsense2.camera_info.name` |
| `camera_serial` | str | `pyrealsense2.camera_info.serial_number` |
| `camera_firmware` | str | `pyrealsense2.camera_info.firmware_version` |
| `depth_scale` | float | 深度値を m に変換する係数（D435 標準は 0.001）|
| `visual_preset` | int | Visual Preset 番号（1=Default）|
| `depth_resolution` | [int, int] | [width, height] |
| `color_resolution` | [int, int] | [width, height] |
| `ir_resolution` | [int, int] | [width, height] |
| `fps` | int | フレームレート |
| `frames_per_condition` | int | 1条件あたりのフレーム数 |

**重要**: `depth_scale` は深度画像を m 単位に変換する際に必要なため、必ず保存する。本ツールでは保存前に既に m 単位に変換済みの float32 として `.npy` 化するので、`depth_scale` は再現性のための記録という位置づけ。

### 5.3 全条件サマリー (`metadata.csv`)

セッション内で完了した条件のサマリー。条件完了ごとに上書き更新される（中断時のリカバリのため）。

```csv
distance_m,angle_deg,dirname,num_frames,started_at,finished_at
0.3,0,z030_theta00,100,2026-04-23T14:25:35.000000,2026-04-23T14:25:48.500000
0.3,15,z030_theta15,100,2026-04-23T14:26:10.000000,2026-04-23T14:26:23.500000
0.3,30,z030_theta30,100,2026-04-23T14:26:45.000000,2026-04-23T14:26:58.500000
...
```

**カラム定義**:

| カラム | 型 | 説明 |
|--------|-----|------|
| `distance_m` | float | 距離 [m] |
| `angle_deg` | int | 角度 [deg] |
| `dirname` | str | 条件サブディレクトリ名 |
| `num_frames` | int | 実際に保存されたフレーム数 |
| `started_at` | str (ISO 8601) | 条件撮影開始時刻 |
| `finished_at` | str (ISO 8601) | 条件撮影終了時刻 |

**用途**: 解析時に「どの条件が完了しているか」「各条件のサンプル数」をすばやく確認できる。

### 5.4 条件サブディレクトリ命名規則

**フォーマット**: `z<距離×100, 3桁ゼロ埋め>_theta<角度, 2桁ゼロ埋め>`

**例**:
- z=0.3 m, θ=0° → `z030_theta00`
- z=0.5 m, θ=15° → `z050_theta15`
- z=1.0 m, θ=75° → `z100_theta75`

この命名により、`ls` でソートしたときに距離・角度の順に並ぶ。

### 5.5 フレームメタデータ (`<condition>/frame_metadata.csv`)

各条件サブディレクトリ内に置かれる、フレーム単位のメタ情報。

```csv
frame_index,timestamp_ms,frame_number,depth_filename,color_filename,ir_left_filename,ir_right_filename
0,1714016735123.456,1234,depth_00000.npy,color_00000.npy,ir_left_00000.npy,ir_right_00000.npy
1,1714016735156.789,1235,depth_00001.npy,color_00001.npy,ir_left_00001.npy,ir_right_00001.npy
...
```

**カラム定義**:

| カラム | 型 | 説明 |
|--------|-----|------|
| `frame_index` | int | 条件内でのフレーム連番（0–99） |
| `timestamp_ms` | float | カメラから取得したタイムスタンプ [ms] |
| `frame_number` | int | カメラ側のフレーム番号（連続性チェック用） |
| `depth_filename` | str | Depth ファイル名（`<condition>/` からの相対）|
| `color_filename` | str | Color ファイル名 |
| `ir_left_filename` | str | IR Left ファイル名 |
| `ir_right_filename` | str | IR Right ファイル名 |

**用途**:
- `timestamp_ms` の差分でフレーム間隔の安定性をチェックできる
- `frame_number` の差が常に 1 であれば、ドロップフレームなし

### 5.6 フレームファイル (`*.npy`)

#### 5.6.1 ファイル命名規則

**フォーマット**: `<stream>_<frame_index, 5桁ゼロ埋め>.npy`

**例**: `depth_00000.npy`, `color_00099.npy`, `ir_left_00042.npy`

#### 5.6.2 各ストリームの shape と dtype

| ストリーム | shape | dtype | 単位 / 意味 |
|-----------|-------|-------|-------------|
| `depth_*.npy` | `(720, 1280)` | `float32` | m 単位、0 は無効 |
| `color_*.npy` | `(720, 1280, 3)` | `uint8` | RGB（cv2 の BGR ではない） |
| `ir_left_*.npy` | `(720, 1280)` | `uint8` | グレースケール輝度 |
| `ir_right_*.npy` | `(720, 1280)` | `uint8` | グレースケール輝度 |

#### 5.6.3 Depth 画像の無効値の扱い

- `depth_*.npy` の値は **m 単位の float32**
- 無効値は **0.0** （NaN ではない）
- 解析時は `depth > 0` のマスクで有効画素を抽出する

理由: pyrealsense2 から取得した Z16 (uint16) は無効を 0 で表現する。これを単純に `* depth_scale` で float32 に変換するため、無効値は自然に 0.0 となる。NaN への変換は意図的に行わない（後段の解析側で必要に応じて変換する）。

#### 5.6.4 Depth と Color の整列

`pyrealsense2.align(rs.stream.color)` を使用して、**Depth を Color フレーム座標系に整列済み**。これにより:

- `depth[y, x]` の対応する RGB 画素は `color[y, x]` で取得できる
- ただし整列処理により、Depth の有効範囲は Color の視野に制限される

IR は整列処理されない（IR は Depth センサ自身の出力なので、整列が定義されない）。

### 5.7 解析時のデータ読み込み例

設計書として、解析側が想定する読み込み方法を明示しておく。

```python
import json
import numpy as np
import pandas as pd
from pathlib import Path

session_dir = Path("sessions/2026-04-23_142530")

# セッション情報
with open(session_dir / "session_info.json") as f:
    session_info = json.load(f)

# 完了条件サマリー
summary = pd.read_csv(session_dir / "metadata.csv")

# 特定条件のフレーム読み込み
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

この読み込み方法を解析スクリプト (`analysis/`) で前提とする。

---

## 6. 実験条件

### 6.1 実験条件の全体像

本ツールが取得対象とする実験条件は、距離 z と角度 θ の2次元グリッドである。

| 軸 | 値の範囲 | 刻み | 点数 |
|----|---------|------|------|
| 距離 z | 0.3 – 1.0 m | 0.1 m | 8 |
| 角度 θ | 0 – 75 deg | 15 deg | 6 |
| **総条件数** | | | **48** |

各条件で **100 フレーム** を連続取得する。

### 6.2 距離レンジの設計根拠

#### 6.2.1 採用値

```python
DISTANCES_M = [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
```

#### 6.2.2 設計根拠

- **下限 0.3 m**: D435 の公称最小測距距離（0.3 m）に一致。これより近距離は IR センサの飽和により無効データが急増するため、本実験では扱わない。
- **植物近傍の中心レンジ 0.5–0.8 m**: 卒業論文の実験で `leaf_target_shot` の撮影距離として使用したレンジ。本研究の応用先である植物近傍観察の主要範囲。
- **上限 1.0 m**: 距離² 依存性（σ_z = a + b·z²）の確認のため、植物近傍より少し広めまでカバー。これより遠距離は本研究の応用範囲外。
- **0.1 m 刻み**: Fankhauser et al. (2015) は 0.3 m 刻み（広域レンジ）だが、本研究は近距離特化のため細かい刻みを採用。距離² 依存の係数同定に十分な解像度。

#### 6.2.3 検討した代替案

| 案 | 内容 | 却下理由 |
|----|------|---------|
| 0.5–1.5 m, 0.1 m 刻み | より遠距離まで | 0.3–0.5 m の short-range 挙動を捉えられない |
| 0.3–3.0 m, 0.3 m 刻み | Fankhauser と同じ | 近距離の解像度が粗すぎる |
| 0.3–1.0 m, 0.05 m 刻み | より細かく | 試行数が倍増、効果に対して過剰 |

### 6.3 角度レンジの設計根拠

#### 6.3.1 採用値

```python
ANGLES_DEG = [0, 15, 30, 45, 60, 75]
```

#### 6.3.2 設計根拠

- **0°**: 法線方向（ターゲットがカメラに正対）。基準条件
- **45° 以下**: ノイズが緩やかに増大する範囲（Fankhauser モデルでは θ²/(π/2-θ)² 項の寄与が小さい）
- **60°, 75°**: ノイズが急増する範囲。植物の葉は斜めから観察することが多いため、高角度のデータが特に重要
- **15° 刻み**: Fankhauser と同一設定。回帰フィットに必要十分な解像度

#### 6.3.3 高角度（90°近傍）を含めない理由

- 90° に近づくと σ_z は理論上発散する（モデル式の分母が 0 に近づく）
- 75° 以上ではターゲット平面の有効投影面積が小さく、ROI 内の有効画素数が不足する
- 90° では原理上深度測定が成立しない

### 6.4 1条件あたりのフレーム数

```python
FRAMES_PER_CONDITION = 100
```

#### 6.4.1 設計根拠

- **Fankhauser (2015) と同一**: 同じ 100 フレームで axial noise の標準偏差を推定。先行研究との比較可能性を確保
- **統計的安定性**: 標準偏差 σ の推定誤差は √(2/(N-1)) に比例。N=100 で誤差は約 14%、N=200 で 10%。100 で十分実用的
- **撮影時間とのトレードオフ**: 100 フレームは 30 fps で約 3.3 秒。1 条件あたり Settling 5 秒 + Capture 3.3 秒 + Saving 0.5 秒 ≈ 9 秒 で完了。48 条件 × 9 秒 = 約 7 分の撮影時間

### 6.5 振動収束待ち時間

```python
SETTLE_TIME_SEC = 5.0
```

#### 6.5.1 設計根拠

- **目的**: ターゲットを移動した直後の機械的振動を収束させる
- **5 秒の妥当性**:
  - 三脚の典型的な減衰時定数は < 1 秒
  - 5 秒は十分なマージン
  - 短すぎる場合、最初の数フレームで振動の影響が残り、外れ値となる
- **検討した代替案**: 3 秒 / 10 秒
  - 3 秒: マージン不足のリスク
  - 10 秒: 全体の撮影時間が大幅増（48 × 5 = 240 秒の追加）

### 6.6 環境条件（実験プロトコル側で守るべき条件）

ツール本体ではなく、実験実施時にユーザー（藤野）が遵守する条件。本ツールは以下を前提として設計されているため、設計書に明記する。

#### 6.6.1 ウォームアップ

- 撮影開始の **20 分以上前** に D435 を起動し、温度を安定させる
- Fankhauser (2015) も同様の手順を採用
- 温度安定前は深度値にドリフトが乗る可能性がある

#### 6.6.2 照明条件

- 室内、直射日光なし
- 天井蛍光灯（または LED 照明）のみ
- 卒業論文の実機実験と同じ照明環境
- 屋外条件（曇天・直射）は本研究のスコープ外（応用先が施設園芸を想定）

#### 6.6.3 ターゲットの配置

- ターゲット中心がカメラ画像中心に写るように設置
- カメラ光軸とターゲット中心の高さを揃える（水準器で確認）
- ターゲット背景に他の物体が入らないようにする
- ターゲット表面に汚れ・反射のないことを確認

#### 6.6.4 距離・角度の精度

- 距離: ±5 mm 以内（メジャーで測定可能な精度）
- 角度: ±2° 以内(床面マーカー or 分度器で設定)
- これらは Fankhauser (2015) と同等の精度水準

### 6.7 撮影セッションの推奨手順

ツールの使い方ではなく、**実験全体の進め方**として推奨する手順。

```
1. 機材セットアップ (15 分)
   - 三脚 2 台を設置（カメラ用、ターゲット用）
   - D435 を電源 ON、20 分ウォームアップ開始
   - 床面に角度マーカー（0°, 15°, ..., 75°）を貼る
   - 距離マーカー（0.3, 0.4, ..., 1.0 m）を貼る

2. ウォームアップ完了確認 (1 分)
   - 20 分経過を確認
   - ライブビューで深度値の安定を目視確認

3. アプリ起動・新セッション作成 (1 分)
   - ツールを起動
   - Connect Camera → New Session

4. 撮影 (約 10–15 分)
   - 各条件について:
     a. ターゲットを所定の z, θ に配置
     b. GUI で対応する z, θ を選択（自動進行されているはず）
     c. Start Capture
     d. 完了を待つ（約 9 秒）
     e. 次の条件へ移動

5. データ確認 (5 分)
   - sessions/<タイムスタンプ>/metadata.csv で 48 条件完了を確認
   - 任意の条件のフレームを目視確認
```

### 6.8 サンプル条件と撮影時間の見積もり

| 段階 | 時間 |
|------|------|
| Settling（振動収束待ち） | 5 秒 |
| Capture（100 フレーム） | 約 3.3 秒（30 fps）|
| Saving（メタデータ書き出し） | 約 0.5 秒 |
| ターゲット移動（人間の作業） | 約 10 秒 |
| **1 条件あたり合計** | **約 19 秒** |
| **48 条件合計** | **約 15 分** |

ウォームアップを除けば、本撮影は半日に余裕で収まる。

---

## 7. GUI 仕様

### 7.1 ウィンドウ全体のレイアウト

```
┌─────────────────────────────────────────────────────────────────────────────┐
│ [Top Bar]                                                                    │
│ [Connect Camera] [New Session]  Session: 2026-04-23_142530    FPS: 28.5     │
├─────────────────────────────────────────────────────────────────────────────┤
│                                                                              │
│ ┌────────────────┐  ┌──────────────────────────────────────────────────┐   │
│ │ Conditions     │  │ Live Preview (Depth | Color | IR Left | IR Right)│   │
│ │ (48 total)     │  │                                                   │   │
│ │                │  │  ┌──────────────┐  ┌──────────────┐             │   │
│ │ z[m]│θ[°]│Stat │  │  │              │  │              │             │   │
│ │ 0.3 │ 0  │done │  │  │  Depth       │  │  Color       │             │   │
│ │ 0.3 │15  │done │  │  │  (colorized) │  │              │             │   │
│ │ 0.3 │30  │capt │  │  │  + ROI box   │  │              │             │   │
│ │ 0.3 │45  │pend │  │  └──────────────┘  └──────────────┘             │   │
│ │ 0.3 │60  │pend │  │                                                   │   │
│ │ 0.3 │75  │pend │  │  ┌──────────────┐  ┌──────────────┐             │   │
│ │ 0.4 │ 0  │pend │  │  │              │  │              │             │   │
│ │  ...           │  │  │  IR Left     │  │  IR Right    │             │   │
│ │ 1.0 │75  │pend │  │  │              │  │              │             │   │
│ │                │  │  └──────────────┘  └──────────────┘             │   │
│ └────────────────┘  └──────────────────────────────────────────────────┘   │
│                                                                              │
├─────────────────────────────────────────────────────────────────────────────┤
│ [Bottom Bar]                                                                 │
│ Distance [m]: [0.3 ▼]  Angle [°]: [30 ▼]  [Start Capture]  [Cancel]         │
│ Status: [capturing] Capturing 100 frames                                     │
│ ████████████████████░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░  47%                     │
│ 47 / 100 frames                                                              │
└─────────────────────────────────────────────────────────────────────────────┘
```

**ウィンドウサイズ**: 1600 × 1000 px（`config.py` で定義）

**全体構成**: 上部バー、左ペイン（条件一覧）、中央ペイン（ライブビュー 2×2）、下部バー（撮影コントロール + ステータス）の4領域。

### 7.2 上部バー (Top Bar)

#### 7.2.1 構成要素

| 要素 | 種類 | 動作 |
|------|------|------|
| `Connect Camera` ボタン | Button | カメラに接続。成功すると無効化される |
| `New Session` ボタン | Button | 新しいセッションを開始。カメラ未接続時は無効 |
| Session ラベル | Text | 現在のセッションID（未作成時は `(none)`） |
| FPS ラベル | Text | ライブビューの実測 FPS |

#### 7.2.2 状態遷移

| アプリ状態 | Connect Camera | New Session | Start Capture |
|-----------|---------------|-------------|---------------|
| 起動直後 | 有効 | 無効 | 無効 |
| カメラ接続後 | 無効 | 有効 | 無効 |
| セッション作成後 | 無効 | 有効 | 有効 |
| 撮影中 | 無効 | 有効 | 無効 |
| 撮影完了後 | 無効 | 有効 | 有効 |

`New Session` は撮影中も押せるが、押すと現在のセッションは終わり、新しいセッションが始まる。誤操作防止のため、確認ダイアログを出すかは将来の改善ポイント。

### 7.3 左ペイン: 条件一覧テーブル

#### 7.3.1 表示内容

48 行のテーブル（48 = 距離 8 × 角度 6）。

| カラム | 幅 | 内容 |
|--------|-----|------|
| `z [m]` | 80px | 距離（小数1桁） |
| `θ [°]` | 60px | 角度（整数） |
| `Status` | 120px | 状態（後述） |

#### 7.3.2 状態の表示

各行の `Status` カラムに以下のいずれかを表示。

| 状態 | 表示テキスト | 想定運用 |
|------|------------|---------|
| `pending` | "pending" | 未実施 |
| `capturing` | "capturing..." | 撮影中（黄色文字、将来対応）|
| `done` | "done" | 撮影成功（緑文字、将来対応）|
| `failed` | "failed" | 失敗（赤文字、将来対応）|
| `cancelled` | "cancelled" | ユーザーキャンセル |

#### 7.3.3 スクロール

48 行全部は一度に画面に収まらないので、テーブルは縦スクロール可能。

#### 7.3.4 行のクリック

将来的には行をクリックして条件を選択できるようにしたいが、第1版では下部バーのコンボボックスから選ぶ仕様とする。

### 7.4 中央ペイン: ライブビュー (2×2)

#### 7.4.1 表示内容

| 位置 | 内容 | サイズ |
|------|------|--------|
| 左上 | Depth (JET カラーマップ + ROI 矩形) | 640×360 px |
| 右上 | Color (RGB) | 640×360 px |
| 左下 | IR Left (グレースケール) | 640×360 px |
| 右下 | IR Right (グレースケール) | 640×360 px |

各ビューの上にラベル（`Depth (colorized)`, `Color`, `IR Left`, `IR Right`）を表示。

#### 7.4.2 Depth の可視化仕様

- カラーマップ: JET（OpenCV `cv2.COLORMAP_JET`）
- 範囲: 0.2 m – 1.5 m（`config.py` で定義）
- 範囲外の値（>1.5 m）: クリップして最赤
- 範囲外の値（<0.2 m）: クリップして最青
- 無効値（0 または NaN）: **黒で表示**

#### 7.4.3 ROI 矩形の重畳

- Depth ビュー上に、現在選択中の距離に応じた中央 ROI 矩形を黄色（255, 255, 0）で描画
- 線幅: 2 px
- ROI サイズは `config.py` の `get_central_roi_size(distance_m)` で定義（距離に応じて自動調整）
- ROI は **解析時に axial noise を抽出する範囲のプレビュー** であり、撮影時の挙動には影響しない

#### 7.4.4 IR の表示

- IR は uint8 の輝度値（0–255）をそのまま表示
- グレースケール → RGB 変換（cv2.COLOR_GRAY2RGB）後、Dear PyGui のテクスチャに渡す

#### 7.4.5 更新頻度

- ライブビュー用バックグラウンドスレッドが最新フレームを保持
- メインループの各反復で `_update_live_textures()` が呼ばれ、最新フレームをテクスチャに反映
- 期待 FPS: 15 fps 以上(NF-1.1)

### 7.5 下部バー: 撮影コントロール

#### 7.5.1 構成要素

| 要素 | 種類 | 動作 |
|------|------|------|
| `Distance [m]` ラベル + コンボ | Combo | 8 候補から距離を選択 |
| `Angle [°]` ラベル + コンボ | Combo | 6 候補から角度を選択 |
| `Start Capture` ボタン | Button | 撮影開始 |
| `Cancel` ボタン | Button | 撮影中断（撮影中のみ有効） |
| Status テキスト | Text | 状態メッセージ表示 |
| 進捗バー | Progress Bar | 撮影進捗を表示 (0.0 – 1.0) |
| 進捗ラベル | Text | "47 / 100 frames" 等 |

#### 7.5.2 Start Capture の挙動

押すと以下が順に発生:

1. 選択中の `(distance, angle)` で `CaptureSession` を作成
2. `Start Capture` を無効化、`Cancel` を有効化
3. バックグラウンドスレッドで撮影開始
4. 進捗が状態テキスト・進捗バー・進捗ラベルに反映される

#### 7.5.3 Cancel の挙動

- 押すと `CaptureSession.cancel()` が呼ばれ、`_cancel_event` がセットされる
- 撮影スレッドは次のフレーム取得前にキャンセルを検知して終了
- それまでに保存されたフレームは残る（中断時のリカバリ）
- 状態は `cancelled` になる

#### 7.5.4 撮影完了後の自動進行

撮影が `done` で終わった場合、次の `pending` 条件を自動選択する。

- 検索順: 距離（小→大）、角度（小→大）の順で次を探す
- 選択後、`Distance` と `Angle` のコンボボックスを更新
- ユーザーは「ターゲットを次の条件に移動 → Start Capture」だけで進められる

### 7.6 進捗の表現

#### 7.6.1 Settling フェーズ（5 秒）

- 進捗バー: 0.0 → 1.0 へ滑らかに進行
- 進捗ラベル: "Settling... 60%" のように表示
- ステータス: "[settling] Settling for 5s"

#### 7.6.2 Capturing フェーズ（100 フレーム）

- 進捗バー: 0.0 → 1.0 へフレーム数に応じて進行
- 進捗ラベル: "47 / 100 frames"
- ステータス: "[capturing] Capturing 100 frames"

#### 7.6.3 Saving フェーズ（短時間）

- 進捗バーは 1.0 のまま
- 進捗ラベル: "100 / 100 frames"
- ステータス: "[saving] Finalizing condition"

#### 7.6.4 終端状態

- `done`: ステータス "[done] Captured 100/100 frames"
- `failed`: ステータス "[failed] <error message>"
- `cancelled`: ステータス "[cancelled] Cancelled at frame N"

### 7.7 エラーメッセージの表示

エラーは以下の方法でユーザーに伝える。

| エラー種類 | 表示方法 | ターミナル出力 |
|-----------|---------|---------------|
| カメラ接続失敗 | ステータステキスト | あり（詳細）|
| 撮影中のフレーム取得失敗 | ステータステキスト + 状態 `failed` | あり（詳細）|
| 保存失敗 | ステータステキスト + 状態 `failed` | あり（詳細）|
| 内部例外 | ステータステキスト | あり（traceback） |

**ポップアップダイアログ**は使わない（操作の流れを止めないため）。重大なエラーもステータステキストで伝える。

### 7.8 キーボード操作

第1版では特に定義しない（全操作はマウスクリック）。将来の改善として:

- `Ctrl+S`: Start Capture
- `Esc`: Cancel
- `Ctrl+N`: New Session

### 7.9 フォントと多言語対応

- 基本は英語表記（GUI上のラベル）
- 日本語フォント（Noto Sans CJK）が利用可能なら自動ロード
- 利用不可でも英語表記なので動作に支障はない

GUI のラベルは英語、ステータスメッセージも英語に統一する（コードの可読性とログの一貫性のため）。

---

## 8. 各モジュールの詳細仕様

### 8.1 `config.py`

#### 8.1.1 責任

実験条件、カメラ設定、GUI 設定の全定数を一箇所に集約する。他のモジュールからは import して参照する。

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

# 保存設定
SESSION_BASE_DIR: str = "./sessions"

# GUI 設定
WINDOW_WIDTH: int = 1600
WINDOW_HEIGHT: int = 1000
PREVIEW_SCALE: float = 0.5
PREVIEW_WIDTH: int = 640    # DEPTH_WIDTH * PREVIEW_SCALE
PREVIEW_HEIGHT: int = 360   # DEPTH_HEIGHT * PREVIEW_SCALE
DEPTH_VIS_MIN_M: float = 0.2
DEPTH_VIS_MAX_M: float = 1.5
```

#### 8.1.3 提供する関数

```python
def get_central_roi_size(distance_m: float) -> Tuple[int, int]:
    """距離に応じた中央 ROI のサイズを返す (width_px, height_px)"""
    # 0.3-0.4 m: (200, 200)
    # 0.4-0.6 m: (150, 150)
    # 0.6-0.8 m: (100, 100)
    # 0.8 m以上: (80, 80)

def condition_dirname(distance_m: float, angle_deg: int) -> str:
    """条件サブディレクトリ名を返す。例: 'z030_theta00'"""
```

#### 8.1.4 制約

- このモジュールは **何も import しない**（標準ライブラリの `typing` は除く）
- 副作用を持たない（関数は純粋）
- 他のモジュールから一方的に参照される

### 8.2 `utils.py`

#### 8.2.1 責任

画像変換と描画の純関数を提供する。状態を持たない。

#### 8.2.2 提供する関数

```python
def colorize_depth(
    depth_m: np.ndarray,
    min_m: float = 0.2,
    max_m: float = 1.5
) -> np.ndarray:
    """
    深度画像 (H, W) float32 を JET カラーマップ画像 (H, W, 3) uint8 RGB に変換。
    無効値（0 または NaN）は黒で表示。
    """

def gray_to_rgb(gray: np.ndarray) -> np.ndarray:
    """
    グレースケール画像 (H, W) uint8/uint16 を RGB (H, W, 3) uint8 に変換。
    uint16 の場合は 8bit に正規化。
    """

def resize_for_preview(
    img: np.ndarray,
    target_w: int,
    target_h: int
) -> np.ndarray:
    """
    画像をリサイズ。INTER_AREA 補間（縮小用）。
    """

def to_dpg_texture(img_rgb: np.ndarray) -> np.ndarray:
    """
    RGB 画像 (H, W, 3) uint8 を Dear PyGui のテクスチャ形式
    (H * W * 4,) float32 RGBA, 0-1 正規化済みフラット配列 に変換。
    アルファチャンネルは常に 1.0。
    """

def draw_roi_rect(
    img_rgb: np.ndarray,
    center_xy: Tuple[int, int],
    size_wh: Tuple[int, int],
    color: Tuple[int, int, int] = (255, 255, 0),
    thickness: int = 2
) -> np.ndarray:
    """
    画像に ROI 矩形を描画して返す（破壊的、入力画像を直接変更）。
    """

def compute_image_center(width: int, height: int) -> Tuple[int, int]:
    """画像中心の座標 (cx, cy) を返す。"""
```

#### 8.2.3 依存

- `numpy`
- `cv2` (OpenCV)
- `typing`

#### 8.2.4 制約

- 全関数は副作用なし（`draw_roi_rect` の例外は明示的に破壊的）
- 状態を持たない（クラスではなく関数群）

### 8.3 `camera.py`

#### 8.3.1 責任

`pyrealsense2` をラップし、D435 への接続・ストリーム取得・切断を提供する。
他のモジュールから `pyrealsense2` を直接呼ばせない。

#### 8.3.2 提供するデータクラス

```python
@dataclass
class FrameSet:
    """1フレーム分の全ストリームデータ"""
    depth_m: np.ndarray         # (H, W) float32, m単位, 0は無効
    color_rgb: np.ndarray       # (H, W, 3) uint8, RGB
    ir_left: np.ndarray         # (H, W) uint8, グレースケール
    ir_right: np.ndarray        # (H, W) uint8, グレースケール
    timestamp_ms: float         # カメラタイムスタンプ
    frame_number: int           # シーケンス番号
```

#### 8.3.3 提供するクラス

```python
class D435Camera:
    """RealSense D435 のラッパー"""
    
    def __init__(self) -> None:
        """インスタンス作成（接続はまだしない）"""
    
    def start(self) -> bool:
        """
        パイプラインを開始する。
        - rs.config でストリーム有効化（Depth/Color/IR L/R, 1280×720@30fps）
        - rs.pipeline.start() で開始
        - depth_sensor.set_option(visual_preset, 1)
        - depth_sensor.set_option(emitter_enabled, 1)
        - depth_sensor.set_option(enable_auto_exposure, 1)
        - 深度スケールを取得して保持
        - デバイス情報を取得して保持
        Returns: 成功時 True, 失敗時 False（例外は内部でキャッチ、ログ出力）
        """
    
    def stop(self) -> None:
        """パイプラインを停止する。例外は内部でキャッチする"""
    
    def is_running(self) -> bool:
        """実行中かどうかを返す"""
    
    def get_depth_scale(self) -> float:
        """深度スケール（unit→m 変換係数）を返す"""
    
    def get_device_info(self) -> dict:
        """
        デバイス情報を返す。キー: name, serial, firmware
        """
    
    def get_frame(self, timeout_ms: int = 5000) -> Optional[FrameSet]:
        """
        1フレーム取得する。
        - pipeline.wait_for_frames(timeout_ms)
        - rs.align(rs.stream.color) で Depth を Color に整列
        - 各ストリームを np.asarray で NumPy 配列化
        - Depth は depth_scale を掛けて float32 m単位に変換
        Returns: 成功時 FrameSet, 失敗時 None
        """
```

#### 8.3.4 重要な実装詳細

- **align の対象**: Depth を Color フレームに整列する (`rs.align(rs.stream.color)`)
- **IR ストリームのインデックス**: Left は 1, Right は 2
- **IR は align しない**: IR は Depth センサ自身の出力なので、整列する意味がない
- **エラーハンドリング**: `start()` と `get_frame()` は例外を内部でキャッチし、適切な戻り値を返す。アプリ全体を落とさない

#### 8.3.5 依存

- `pyrealsense2`
- `numpy`
- `config.py`

#### 8.3.6 制約

- GUI への依存なし（`gui.py` を import しない）
- 状態は `_pipeline`, `_depth_scale`, `_device_info`, `_is_running` のみ

### 8.4 `storage.py`

#### 8.4.1 責任

セッション管理とフレーム保存を提供する。ディレクトリ作成、`.npy` 書き出し、メタデータCSV/JSONの管理。

#### 8.4.2 提供するデータクラス

```python
@dataclass
class SessionInfo:
    """セッション全体のメタ情報（session_info.json に対応）"""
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
    """1フレームのメタ情報（frame_metadata.csv の1行に対応）"""
    frame_index: int
    timestamp_ms: float
    frame_number: int
    depth_filename: str
    color_filename: str
    ir_left_filename: str
    ir_right_filename: str
```

#### 8.4.3 提供するクラス

```python
class SessionStorage:
    """撮影セッションのデータ保存を管理する"""
    
    def __init__(self) -> None:
        """インスタンス作成（セッションはまだ作らない）"""
    
    def create_session(
        self,
        camera_info: dict,
        depth_scale: float
    ) -> str:
        """
        新しいセッションを開始する。
        - タイムスタンプから session_id を生成
        - sessions/<session_id>/ ディレクトリを作成
        - SessionInfo を作成して session_info.json に保存
        - 内部状態を初期化
        Returns: session_id (タイムスタンプ文字列)
        """
    
    def get_session_dir(self) -> Optional[Path]:
        """現在のセッションディレクトリを返す（未作成時は None）"""
    
    def start_condition(
        self,
        distance_m: float,
        angle_deg: int
    ) -> bool:
        """
        新しい条件の撮影を開始する。
        - 条件サブディレクトリを作成
        - 内部状態（フレームメタデータリストなど）を初期化
        Returns: 成功時 True
        """
    
    def save_frame(
        self,
        frame_index: int,
        frame_set: FrameSet
    ) -> bool:
        """
        フレームを .npy で保存する。
        - depth_<index>.npy, color_<index>.npy, ir_left_<index>.npy, ir_right_<index>.npy
        - FrameMetadata を内部リストに追加
        Returns: 成功時 True, 失敗時 False
        """
    
    def finish_condition(self) -> bool:
        """
        現在の条件の撮影を終了する。
        - frame_metadata.csv を書き出し
        - サマリー行を _summary_rows に追加
        - metadata.csv を再書き出し（中断対策）
        - 内部状態をクリア
        Returns: 成功時 True
        """
    
    def get_completed_conditions(self) -> List[Dict]:
        """これまで完了した条件のリストを返す"""
```

#### 8.4.4 重要な実装詳細

- **メタデータ CSV の書き出しタイミング**: 条件完了ごとに metadata.csv を毎回上書き。途中で中断しても、それまでの完了分は残る
- **ファイル名の0埋め**: 5桁（`depth_00000.npy`）で命名し、ソート順がフレーム順と一致
- **エラーハンドリング**: 各メソッドは例外を内部でキャッチし、bool で成否を返す。例外を上位に伝播させない（GUIが落ちないため）

#### 8.4.5 依存

- `pathlib.Path`
- `json`, `csv`
- `datetime`
- `numpy`
- `dataclasses`
- `config.py`
- `camera.py`（`FrameSet` を import）

#### 8.4.6 制約

- GUI への依存なし
- カメラへの依存なし（`FrameSet` は型として参照するのみ）

### 8.5 `capture.py`

#### 8.5.1 責任

1条件分の撮影フェーズ（Settling → Capturing → Saving）を管理する。
バックグラウンドスレッドで動作し、進捗をコールバックで通知する。

#### 8.5.2 提供する Enum

```python
class CaptureState(Enum):
    IDLE = "idle"
    SETTLING = "settling"
    CAPTURING = "capturing"
    SAVING = "saving"
    DONE = "done"
    FAILED = "failed"
    CANCELLED = "cancelled"
```

#### 8.5.3 提供するクラス

```python
class CaptureSession:
    """1条件分の撮影セッション"""
    
    def __init__(
        self,
        camera: D435Camera,
        storage: SessionStorage,
        on_progress: Optional[Callable[[int, int], None]] = None,
        on_state: Optional[Callable[[CaptureState, str], None]] = None,
        on_settle_progress: Optional[Callable[[float], None]] = None
    ) -> None:
        """
        Args:
            camera: D435Camera インスタンス
            storage: SessionStorage インスタンス
            on_progress: (current_frame, total_frames) を受けるコールバック
            on_state: (state, message) を受けるコールバック
            on_settle_progress: 振動収束待ちの進捗 (0.0-1.0) を受けるコールバック
        """
    
    def get_state(self) -> CaptureState:
        """現在の状態を返す（スレッドセーフ）"""
    
    def is_running(self) -> bool:
        """SETTLING / CAPTURING / SAVING のいずれかなら True"""
    
    def start(self, distance_m: float, angle_deg: int) -> bool:
        """
        撮影を開始する。バックグラウンドスレッドで動作。
        Returns: 開始に成功したら True
        """
    
    def cancel(self) -> None:
        """撮影をキャンセルする（_cancel_event をセット）"""
    
    def wait(self, timeout: Optional[float] = None) -> None:
        """撮影スレッドの終了を待つ"""
```

#### 8.5.4 内部メソッド `_run()` の振る舞い

```
def _run(self, distance_m, angle_deg):
    1. storage.start_condition(distance_m, angle_deg)
       失敗 → state = FAILED, return
    
    2. Phase 1: Settling
       - state = SETTLING
       - on_state(SETTLING, "Settling for 5s")
       - 5秒のループ:
         - cancel チェック → CANCELLED
         - on_settle_progress(progress)
       
    3. Phase 2: Capturing
       - state = CAPTURING
       - on_state(CAPTURING, "Capturing 100 frames")
       - 100回ループ:
         - cancel チェック → CANCELLED
         - frame = camera.get_frame()
         - 失敗時はリトライカウント増加、5回失敗で FAILED
         - storage.save_frame(i, frame)
         - on_progress(captured, 100)
    
    4. Phase 3: Saving
       - state = SAVING
       - on_state(SAVING, "Finalizing condition")
       - storage.finish_condition()
    
    5. 完了
       - state = DONE
       - on_state(DONE, "Captured N/100 frames")
```

#### 8.5.5 スレッドセーフティ

- `_state` は `threading.Lock` で保護
- `_cancel_event` は `threading.Event`(スレッドセーフ)
- コールバックは撮影スレッドから呼ばれる。GUI 側でメインスレッドに転送する場合は GUI 側の責任

#### 8.5.6 依存

- `threading`, `time`
- `enum`
- `camera.py` (D435Camera, FrameSet)
- `storage.py` (SessionStorage)
- `config.py`

### 8.6 `gui.py`

#### 8.6.1 責任

Dear PyGui を用いた UI 構築。ユーザー操作の受付とライブビュー描画。
他のモジュール（camera, capture, storage）を統合する。

#### 8.6.2 提供するクラス

```python
class CaptureApp:
    """Dear PyGui のメインアプリケーション"""
    
    def __init__(self) -> None:
        """インスタンス作成(GUIはまだ構築しない)"""
    
    def setup(self) -> None:
        """
        Dear PyGui を初期化し、UIを構築する。
        - dpg.create_context()
        - dpg.create_viewport()
        - フォントレジストリ設定
        - テクスチャ登録
        - メインウィンドウ構築（top bar / left pane / center pane / bottom bar）
        - dpg.setup_dearpygui()
        """
    
    def run(self) -> None:
        """
        メインループを実行する。
        - dpg.show_viewport()
        - while dpg.is_dearpygui_running():
            - self._update_live_textures()
            - dpg.render_dearpygui_frame()
        - shutdown()
        """
    
    def shutdown(self) -> None:
        """終了処理。ライブビュー停止、撮影キャンセル、カメラ停止、context 破棄"""
```

#### 8.6.3 主要な内部メソッド

| メソッド | 役割 |
|---------|------|
| `_register_textures()` | Depth/Color/IR L/R の4テクスチャを登録 |
| `_build_top_bar()` | 上部バー構築 |
| `_build_left_pane()` | 条件一覧テーブル構築 |
| `_build_center_pane()` | ライブビュー（2×2）構築 |
| `_build_bottom_bar()` | 撮影コントロール構築 |
| `_on_connect_camera()` | カメラ接続ボタンのコールバック |
| `_on_new_session()` | New Session ボタンのコールバック |
| `_on_distance_changed()` | 距離コンボの変更コールバック |
| `_on_angle_changed()` | 角度コンボの変更コールバック |
| `_on_start_capture()` | Start Capture ボタンのコールバック |
| `_on_cancel_capture()` | Cancel ボタンのコールバック |
| `_on_capture_progress()` | 撮影進捗のコールバック |
| `_on_settle_progress()` | 振動収束進捗のコールバック |
| `_on_capture_state()` | 撮影状態変化のコールバック |
| `_auto_advance_condition()` | 次の pending 条件へ自動進行 |
| `_start_live_view()` | ライブビュースレッド起動 |
| `_live_loop()` | ライブビューバックグラウンドループ |
| `_update_live_textures()` | 最新フレームをテクスチャに反映 |
| `_set_status()` | ステータステキスト更新 |

#### 8.6.4 GUI 要素のタグ命名規則

すべての GUI 要素にタグを付け、定数として定義する。タグはクラス変数として `TAG_` で始める。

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

#### 8.6.5 依存

- `dearpygui.dearpygui`
- `numpy`, `threading`, `time`
- `camera.py`, `capture.py`, `storage.py`
- `config.py`, `utils.py`

### 8.7 `main.py`

#### 8.7.1 責任

エントリポイント。CaptureApp のインスタンス化と起動のみ。

#### 8.7.2 実装

```python
from gui import CaptureApp

def main():
    app = CaptureApp()
    app.setup()
    app.run()

if __name__ == "__main__":
    main()
```

#### 8.7.3 制約

- 最小限のコードのみ
- ロジックを書かない

---

## 9. エラーハンドリング方針

### 9.1 基本方針

本ツールのエラーハンドリングは以下の原則に従う。

**原則1: ツールは死なせない**
個別のエラーで GUI 全体が落ちないこと。エラーは適切にキャッチし、状態に反映してユーザーに通知する。

**原則2: データを残す**
撮影途中で何かが失敗しても、それまでに保存したフレームは破棄しない。完了済み条件のメタデータも保持する。

**原則3: ユーザーに伝える**
エラーは GUI のステータステキストで明示する。ターミナル出力だけに頼らない。

**原則4: ログを残す**
ターミナル出力（print）には詳細なエラー情報を残す。後から問題を追跡できるようにする。

### 9.2 エラーの分類

エラーを発生源・深刻度で分類する。

| 分類 | 例 | 対応方針 |
|------|-----|---------|
| **回復可能** | フレーム取得の単発失敗 | リトライ、継続 |
| **条件単位の失敗** | 5 回連続フレーム失敗、保存失敗 | 該当条件を `failed` にして次の操作受付 |
| **セッション単位の失敗** | カメラ切断 | セッション中断、再接続要求 |
| **致命的エラー** | 設定ファイル不正、メモリ不足 | アプリ終了 |

### 9.3 各モジュールのエラーハンドリング

#### 9.3.1 `camera.py`

**`D435Camera.start()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| デバイス未接続 | `pyrealsense2` の例外 | キャッチ、`False` 返却、ターミナルにログ |
| ストリーム設定失敗 | `pyrealsense2` の例外 | キャッチ、cleanup 実行、`False` 返却 |
| プリセット設定失敗 | `supports()` で false | エラーにせず、警告を出して継続 |

**`D435Camera.get_frame()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| タイムアウト | `wait_for_frames` の例外 | キャッチ、`None` 返却 |
| Depth フレーム欠損 | `get_depth_frame()` が偽 | `None` 返却 |
| IR フレーム欠損 | `get_infrared_frame()` が None | ゼロ配列で代替（全体を None にしない） |
| デバイス切断 | 連続失敗 | 呼び出し側で検知、再接続を促す |

**`D435Camera.stop()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| パイプライン停止失敗 | `pipeline.stop()` の例外 | キャッチ、ログのみ。cleanup は必ず実行 |

#### 9.3.2 `storage.py`

**`SessionStorage.create_session()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| ディレクトリ作成失敗 | `mkdir` の例外 | キャッチ、上位に伝播（セッション開始不可）|
| `session_info.json` 書き出し失敗 | `open`/`json.dump` の例外 | キャッチ、ログ、ディレクトリは残す |

**`SessionStorage.start_condition()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| 条件サブディレクトリ作成失敗 | `mkdir` の例外 | キャッチ、`False` 返却 |
| セッション未作成状態で呼ばれた | `_session_dir is None` | `False` 返却 |

**`SessionStorage.save_frame()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| `np.save` 失敗（ディスク満杯等） | 例外 | キャッチ、`False` 返却、撮影スレッドが FAILED に遷移 |
| 条件未開始状態で呼ばれた | `_current_condition_dir is None` | `False` 返却 |

**`SessionStorage.finish_condition()`**

| エラー | 検出方法 | 対応 |
|--------|---------|------|
| `frame_metadata.csv` 書き出し失敗 | 例外 | キャッチ、ログ、`False` 返却 |
| `metadata.csv` 書き出し失敗 | 例外 | キャッチ、ログ、`True` 返却（既保存フレームは残る）|

#### 9.3.3 `capture.py`

**`CaptureSession._run()`**

| 段階 | エラー | 対応 |
|------|--------|------|
| `start_condition()` 失敗 | 戻り値 `False` | `state = FAILED`, return |
| Settling 中のキャンセル | `_cancel_event` セット | `state = CANCELLED`, return |
| `get_frame()` 失敗（単発） | `None` 返却 | リトライ、`failed_count += 1` |
| `get_frame()` 失敗（5回連続） | `failed_count > 5` | `state = FAILED`, return |
| `save_frame()` 失敗 | 戻り値 `False` | `state = FAILED`, return（即座に） |
| Capturing 中のキャンセル | `_cancel_event` セット | `state = CANCELLED`, return |
| `finish_condition()` 失敗 | 戻り値 `False` | `state = FAILED`, return |
| 想定外の例外 | `try/except Exception` | `state = FAILED`, ログ、return |

#### 9.3.4 `gui.py`

GUI レベルのエラーハンドリングは以下:

| イベント | エラー | 対応 |
|---------|--------|------|
| Connect Camera | `start()` が `False` | ステータスに "Failed to connect to camera" を表示 |
| New Session | `create_session()` で例外 | キャッチ、ステータスにエラー表示 |
| Start Capture | カメラ未接続/セッション未作成 | ボタン無効化で防止 |
| Start Capture | `CaptureSession.start()` が `False` | ステータスに "Failed to start capture" を表示 |
| ライブビュースレッドの例外 | `try/except Exception` | ログのみ、スレッドは継続 |
| 終了時 | shutdown 中の例外 | キャッチ、ログのみ |

### 9.4 ユーザーへのエラー通知

#### 9.4.1 ステータステキストの形式

```
Status: [<state>] <message>
```

例:
- `Status: Connecting to camera...`
- `Status: [done] Captured 100/100 frames`
- `Status: [failed] Save failed at frame 47`
- `Status: [failed] Too many failed frames`

#### 9.4.2 条件テーブルの状態表示

撮影失敗時、該当条件の Status カラムが以下に変わる:
- `failed`: 何らかの理由で撮影失敗
- `cancelled`: ユーザーがキャンセル

#### 9.4.3 進捗バーの扱い

エラー発生時、進捗バーは「失敗時の値」のまま停止する（リセットしない）。これにより「どこで止まったか」が視覚的にわかる。

### 9.5 ログ出力

#### 9.5.1 ログの形式

```
[<module>] <message>
```

例:
- `[D435Camera] start failed: <exception details>`
- `[SessionStorage] save_frame error: <exception details>`
- `[GUI] Camera connected: D435 (S/N: 048522071234)`

#### 9.5.2 ログの宛先

第1版ではターミナル（`print`）のみ。ファイルログは将来の改善ポイント。

#### 9.5.3 ログレベル

第1版では区別しない（全て `print`）。将来 `logging` モジュールに移行する場合の階層:

| レベル | 用途 |
|--------|------|
| DEBUG | 詳細な動作トレース |
| INFO | 通常の状態変化 |
| WARNING | 問題はあるが継続可能 |
| ERROR | 個別操作の失敗 |
| CRITICAL | アプリ継続不可能 |

### 9.6 復旧戦略

#### 9.6.1 撮影失敗からの復旧

**シナリオ**: 条件 `z050_theta30` の撮影中に保存失敗
**ツールの動作**:
1. 撮影スレッドが FAILED 状態に遷移
2. それまでに保存されたフレーム（例: 47枚）は `z050_theta30/` に残る
3. `frame_metadata.csv` は書き出されない（または部分書き出し）
4. `metadata.csv` には該当条件の行は追加されない

**ユーザーの対応**:
1. ステータスメッセージを確認
2. ディスク空き容量等を確認
3. 同じ条件で再度 Start Capture
4. 再撮影成功時、既存のフレームファイルは上書きされる

#### 9.6.2 アプリクラッシュからの復旧

**シナリオ**: 何らかの致命的エラーでアプリが落ちた
**残っているもの**:
- セッションディレクトリ
- `session_info.json`
- `metadata.csv`（クラッシュ前に完了した条件まで）
- 各条件サブディレクトリ（フレームファイル含む）

**ユーザーの対応**:
1. アプリ再起動
2. New Session で**新しい**セッションを作る（既存セッションへの追記はしない）
3. または、解析時に `metadata.csv` から完了条件を確認し、未完了分のみ別途撮影

**設計上の判断**: 既存セッションへの再開機能は実装しない（複雑度が増し、メリットが薄い）。

#### 9.6.3 カメラ切断からの復旧

**シナリオ**: USB ケーブルが抜けた等でカメラが切断
**ツールの動作**:
1. `get_frame()` が連続失敗
2. ライブビューが止まる
3. 撮影中だった場合、5回失敗で FAILED に遷移

**ユーザーの対応**:
1. USB ケーブル接続確認
2. アプリ再起動（`Disconnect/Reconnect` ボタンは第1版では実装しない）

### 9.7 既知の制約

設計上、本ツールでは以下のシナリオに対応しない。これは「対応しない」と明示することで、Claude Code が過剰実装しないようにするため。

- **既存セッションへの追記**: New Session は常に新規作成
- **完了条件の自動スキップ**: 既に done の条件もユーザー操作で再撮影可能（上書き）
- **カメラの動的再接続**: 切断時はアプリ再起動
- **複数カメラの同時使用**: 1台のみ対応
- **ネットワーク経由の保存**: ローカルディスクのみ
- **撮影中のセッション切替**: 撮影中は New Session を押しても安全に動作するが、推奨しない

---

## 10. 実装ステップ

### 10.1 この章の目的

本章は、本設計書を読んだ Claude Code が **どの順序で実装を進めるべきか** を指示する。各ステップでは、実装対象、確認方法、次ステップへの遷移条件を明記する。

設計書全体を一度に読んでから実装するのではなく、フェーズごとに区切って実装し、各フェーズで動作確認することを推奨する。これにより、問題発生時の切り分けが容易になる。

### 10.2 実装フェーズ全体像

| Phase | 内容 | 想定工数 |
|-------|------|---------|
| **Phase 0** | 環境準備とリポジトリ構造 | 30 分 |
| **Phase 1** | `config.py` と `utils.py`（基盤） | 30 分 |
| **Phase 2** | `camera.py`（センサ層） | 1 時間 |
| **Phase 3** | `storage.py`（保存層） | 1 時間 |
| **Phase 4** | `capture.py`（制御層） | 1 時間 |
| **Phase 5** | `gui.py`（GUI 層） | 2–3 時間 |
| **Phase 6** | `main.py` と統合テスト | 30 分 |
| **合計** | | **約 7 時間** |

### 10.3 Phase 0: 環境準備とリポジトリ構造

#### 10.3.1 実装内容

- `~/workspaces/d435-noise-modeling/` の `capture/` サブディレクトリを作成
- `requirements.txt` を作成
- 仮想環境を作成し、依存パッケージをインストール
- `.gitignore` を確認（プロジェクトルートに既にあるはず）

#### 10.3.2 ファイル

```
capture/
├── requirements.txt
└── README.md
```

#### 10.3.3 `requirements.txt`

```
pyrealsense2>=2.55
dearpygui>=2.0
numpy>=1.24
opencv-python>=4.8
```

#### 10.3.4 確認方法

```bash
cd ~/workspaces/d435-noise-modeling/capture
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
python3 -c "import pyrealsense2, dearpygui.dearpygui, numpy, cv2; print('OK')"
```

`OK` が表示されれば次へ。

### 10.4 Phase 1: `config.py` と `utils.py`

#### 10.4.1 実装対象

- `config.py`: 第 8.1 節の仕様通り
- `utils.py`: 第 8.2 節の仕様通り

#### 10.4.2 確認方法

```bash
python3 -c "from config import DISTANCES_M, ANGLES_DEG; print(DISTANCES_M, ANGLES_DEG)"
python3 -c "
import numpy as np
from utils import colorize_depth, gray_to_rgb
depth = np.full((720, 1280), 0.5, dtype=np.float32)
out = colorize_depth(depth)
assert out.shape == (720, 1280, 3) and out.dtype == np.uint8
gray = np.zeros((720, 1280), dtype=np.uint8)
out = gray_to_rgb(gray)
assert out.shape == (720, 1280, 3)
print('OK')
"
```

#### 10.4.3 完了条件

- 全関数がエラーなく実行できる
- 戻り値の shape と dtype が仕様通り

### 10.5 Phase 2: `camera.py`

#### 10.5.1 実装対象

- `FrameSet` データクラス
- `D435Camera` クラス（第 8.3 節の仕様通り）

#### 10.5.2 確認方法

D435 を USB 接続した状態で:

```python
# test_camera.py（一時的なテストスクリプト、あとで削除）
from camera import D435Camera

cam = D435Camera()
ok = cam.start()
assert ok, "Camera start failed"

print("Device info:", cam.get_device_info())
print("Depth scale:", cam.get_depth_scale())

frame = cam.get_frame()
assert frame is not None, "Frame acquisition failed"
print(f"Depth shape: {frame.depth_m.shape}, dtype: {frame.depth_m.dtype}")
print(f"Depth range: {frame.depth_m[frame.depth_m > 0].min():.3f} - {frame.depth_m.max():.3f} m")
print(f"Color shape: {frame.color_rgb.shape}")
print(f"IR Left shape: {frame.ir_left.shape}")
print(f"IR Right shape: {frame.ir_right.shape}")

cam.stop()
print("OK")
```

#### 10.5.3 完了条件

- `start()` が成功する
- `get_frame()` で 4 ストリーム全てが取得できる
- 各ストリームの shape と dtype が仕様通り
- `stop()` が例外なく完了する

### 10.6 Phase 3: `storage.py`

#### 10.6.1 実装対象

- `SessionInfo`, `FrameMetadata` データクラス
- `SessionStorage` クラス（第 8.4 節の仕様通り）

#### 10.6.2 確認方法

```python
# test_storage.py
import numpy as np
from storage import SessionStorage
from camera import FrameSet

storage = SessionStorage()
info = {"name": "Test D435", "serial": "TEST123", "firmware": "1.0"}
session_id = storage.create_session(info, depth_scale=0.001)
print(f"Session: {session_id}")

storage.start_condition(distance_m=0.5, angle_deg=15)

# ダミーフレームを5枚保存
for i in range(5):
    fs = FrameSet(
        depth_m=np.full((720, 1280), 0.5, dtype=np.float32),
        color_rgb=np.zeros((720, 1280, 3), dtype=np.uint8),
        ir_left=np.zeros((720, 1280), dtype=np.uint8),
        ir_right=np.zeros((720, 1280), dtype=np.uint8),
        timestamp_ms=1000.0 + i * 33.3,
        frame_number=i,
    )
    ok = storage.save_frame(i, fs)
    assert ok

storage.finish_condition()

# 検証
import os
session_dir = storage.get_session_dir()
assert (session_dir / "session_info.json").exists()
assert (session_dir / "metadata.csv").exists()
assert (session_dir / "z050_theta15" / "depth_00000.npy").exists()
assert (session_dir / "z050_theta15" / "frame_metadata.csv").exists()
print("OK")
```

#### 10.6.3 完了条件

- ディレクトリ構造が第 5 章の仕様通りに作成される
- `.npy` の中身を `np.load` で読み戻せる
- メタデータ CSV / JSON が読める形式で書かれる

### 10.7 Phase 4: `capture.py`

#### 10.7.1 実装対象

- `CaptureState` Enum
- `CaptureSession` クラス（第 8.5 節の仕様通り）

#### 10.7.2 確認方法

D435 接続済みの状態で:

```python
# test_capture.py
import time
from camera import D435Camera
from storage import SessionStorage
from capture import CaptureSession, CaptureState

cam = D435Camera()
cam.start()

storage = SessionStorage()
storage.create_session(cam.get_device_info(), cam.get_depth_scale())

states_log = []
def on_state(state, msg):
    print(f"State: {state.value} - {msg}")
    states_log.append(state)

def on_progress(cur, total):
    if cur % 10 == 0 or cur == total:
        print(f"Progress: {cur}/{total}")

session = CaptureSession(
    camera=cam,
    storage=storage,
    on_progress=on_progress,
    on_state=on_state,
)
session.start(distance_m=0.5, angle_deg=15)
session.wait(timeout=30)

assert CaptureState.DONE in states_log, f"Expected DONE, got {states_log}"
cam.stop()
print("OK")
```

#### 10.7.3 完了条件

- 約 9 秒（5秒 Settling + 3.3秒 Capture + α）で完了
- 100 個の `.npy` ファイル群が保存される
- 状態遷移が IDLE → SETTLING → CAPTURING → SAVING → DONE の順で発生
- キャンセルテストも追加で実施（`session.cancel()` で CANCELLED に遷移）

### 10.8 Phase 5: `gui.py`

#### 10.8.1 実装対象

- `CaptureApp` クラス（第 7 章のレイアウトと第 8.6 節の仕様通り）

#### 10.8.2 実装サブステップ

GUI は最も大きいモジュールなので、内部で4ステップに分けて実装する。

**Step 5-1**: ウィンドウとテクスチャ登録のみ（カメラなしで起動確認）
**Step 5-2**: ライブビューを動かす（カメラ接続 → 4 ペイン表示）
**Step 5-3**: 撮影機能を組み込む（Start/Cancel ボタン、進捗表示）
**Step 5-4**: 条件一覧テーブルと自動進行を実装

#### 10.8.3 確認方法

各サブステップで動作確認:

- Step 5-1: アプリが起動し、空のウィンドウが表示される
- Step 5-2: Connect Camera で D435 が繋がり、4 ペインに映像が出る
- Step 5-3: Start Capture で 100 枚撮影される、Cancel でキャンセルできる
- Step 5-4: 撮影完了後、テーブルが更新され、次の条件が自動選択される

#### 10.8.4 完了条件

- GUI 全体が仕様通り動作する
- 60 秒以上動かしてもクラッシュしない
- 終了時にカメラが正しく切断される

### 10.9 Phase 6: `main.py` と統合テスト

#### 10.9.1 実装対象

- `main.py`（第 8.7 節の仕様通り）

#### 10.9.2 統合テスト手順

実機 D435 を接続して、以下のシナリオを実行する。

**シナリオA: ハッピーパス**
1. `python3 main.py` でアプリ起動
2. Connect Camera → カメラ接続
3. New Session → セッション作成
4. ターゲットを z=0.5, θ=0 に配置
5. Distance=0.5, Angle=0 を選択
6. Start Capture → 100 フレーム撮影
7. 完了後、自動的に z=0.5, θ=15 が選択されることを確認
8. アプリ終了

**シナリオB: キャンセル**
1. Start Capture
2. Settling 中に Cancel → 状態が cancelled になる
3. もう一度 Start Capture
4. Capturing 中に Cancel → 状態が cancelled になる、保存途中のフレームは残る

**シナリオC: 連続撮影**
1. 5 条件分を連続して撮影
2. metadata.csv に 5 行のサマリーが記録される
3. 各条件の `.npy` ファイル群が正しく生成される

#### 10.9.3 完了条件

- 全シナリオが期待通り動作する
- データが第 5 章のディレクトリ構造で残る
- 解析側のサンプルコード（第 5.7 節）でデータが読み込める

### 10.10 実装時の注意点

Claude Code が実装する際に特に注意すべき点を列挙する。

#### 10.10.1 import 順序

各ファイルの先頭で標準ライブラリ → サードパーティ → 自モジュールの順に import する。

```python
# 標準ライブラリ
import threading
import time
from typing import Optional

# サードパーティ
import numpy as np
import dearpygui.dearpygui as dpg

# 自モジュール
from camera import D435Camera, FrameSet
from config import DEPTH_WIDTH, DEPTH_HEIGHT
```

#### 10.10.2 型ヒント

全ての public な関数・メソッドに型ヒントを付ける。`typing` の `Optional`, `List`, `Tuple`, `Dict`, `Callable` を使う。

#### 10.10.3 docstring

クラス・public メソッドには docstring を書く。形式は Google スタイル(Args / Returns / Raises)。

#### 10.10.4 エラーハンドリング

第 9 章の方針に従う。例外を握りつぶしすぎず、ログだけは残す。

```python
try:
    result = some_operation()
except Exception as e:
    print(f"[ModuleName] some_operation failed: {e}")
    return False
```

#### 10.10.5 スレッドセーフティ

`CaptureApp` の `_latest_frame` は `_frame_lock` で保護する。`CaptureSession` の `_state` は `_lock` で保護する。

#### 10.10.6 タグ命名

Dear PyGui のタグは衝突しないようにユニークにする。`CaptureApp` のクラス変数として `TAG_` プレフィックス付きで定義する（第 8.6.4 節）。

#### 10.10.7 不要な依存追加の禁止

設計書に書かれていないパッケージは追加しない。`requirements.txt` の4つのみで実装する。

### 10.11 Claude Code への指示テンプレート

研究 PC で Claude Code を起動した後、以下のように指示を出す想定:

```
このリポジトリの docs/capture_tool_design.md を読んでください。
これに基づいて capture/ ディレクトリに撮影ツールを実装します。

実装は第10章「実装ステップ」の Phase 順に進めてください。
各 Phase が完了したら、その Phase の確認方法を実行して動作を確認し、
問題なければ次の Phase に進んでください。

実装中、設計書の仕様で曖昧な点があれば、その都度質問してください。
勝手に解釈して実装を進めないでください。

それでは、Phase 0 から始めてください。
```

これにより、Claude Code は設計書を参照しながら段階的に実装を進められる。

---

## 改訂履歴

| バージョン | 日付 | 変更内容 |
|-----------|------|---------|
| 1.0 | 2026-04-23 | 初版作成 |
