# 開発者向けメモ

## 構成

| パス | 内容 |
|---|---|
| `driver/` | SteamVR ドライバ `driver_trackingstabilizer.dll`（デバイス登録なし・フックと記録のみ） |
| `filter/` | Phase 1 のフィルタ `TrackingFilter`（OpenVR の実行時機能に依存しない） |
| `tools/ots-replay/` | 記録をフィルタに通して再生し、フィルタ後の `.otsrec` を書き出す |
| `common/` | ドライバとツールで共有する定数・記録フォーマット |
| `tools/ots-overlay/` | SteamVR ダッシュボードとデスクトップのウィンドウに出す管理画面（RmlUi）。仕様は [docs/phase2.md](phase2.md) |
| `tools/ots-cli/` | 制御パイプ経由で記録の開始/停止・マーカー・実験プロトコルを実行する CLI |
| `tools/ots-testdriver/` | SteamVR での自動検証用。決まった動きと故障を再現する仮想デバイスのドライバと、結果を確かめる `ots-vrcheck`（配布物には入れない） |
| `tools/analysis/` | `.otsrec` の読み込み・CSV 出力・グラフ化（Python） |
| `tests/` | フィルタの単体テスト、ドライバの結合テスト、記録フォーマットの往復テスト |
| `external/` | openvr SDK / MinHook / RmlUi / FreeType / lunasvg（git submodule） |

## ビルド

Visual Studio 2022（C++ ワークロード）が必要。CMake は VS 付属のものでよい。

```powershell
git submodule update --init --recursive --depth 1
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
```

`build/package/trackingstabilizer/` に SteamVR から読み込める形のドライバフォルダが生成される。

## インストール（利用者向け）

リリースの zip を展開し、SteamVR を終了してから `Setup.cmd` をダブルクリックして [1] を選ぶ。
ドライバとアプリが `%LOCALAPPDATA%\OpenVR-TrackingStabilizer` に入り、SteamVR への登録（ドライバ・アプリの自動起動）と
スタートメニューのショートカットまで済む。管理者権限は不要。更新も同じ手順、削除は [2]。
手順の詳細は [installer/README.txt](../installer/README.txt)。

## 配布物の作成

```powershell
.\scripts\make-release.ps1   # Release ビルドして build\dist\OpenVR-TrackingStabilizer-<version>.zip を作る
```

zip には `driver\`（ドライバ）、`app\`（管理画面）、インストーラ（`Setup.cmd` / `setup.ps1`）、`README.txt`、
`THIRD_PARTY_NOTICES.txt`（各サブモジュールのライセンスから生成）が入る。バージョンはルートの `CMakeLists.txt` の `project(... VERSION)`。

## 開発中のインストール

SteamVR を終了した状態で:

```powershell
.\scripts\install-driver.ps1             # ビルドしたドライバを %LOCALAPPDATA%\OpenVR-TrackingStabilizer\driver にコピーして登録
.\scripts\install-driver.ps1 -Uninstall  # 登録解除と削除
```

管理画面はビルドフォルダの `ots-overlay.exe` を一度起動すれば登録される（インストール版から切り替えたときも、起動したほうに登録し直す）。

問題が起きたときは SteamVR の設定 → スタートアップ/シャットダウン → アドオンの管理 で無効化するか、
`steamvr.vrsettings` の `driver_trackingstabilizer.enable` を `false` にする。

## 設定（`steamvr.vrsettings` の `driver_trackingstabilizer`）

| キー | 既定 | 説明 |
|---|---|---|
| `hookPoses` | `true` | `IVRServerDriverHost::TrackedDevicePoseUpdated` をフックしてポーズを記録（フィルタにも必要） |
| `filterEnabled` ほか | — | Phase 1 のフィルタの設定。一覧は [docs/phase1.md](phase1.md) |
| `filterIncludeSerials` / `filterExcludeSerials` | `""` | デバイスごとの補正の切り替え（シリアルのカンマ区切り）。管理画面から設定する |
| `smoothing` | `0` | ジッター補正（0–100 %） |
| `hookDriverLog` | `true` | `IVRDriverLog::Log` をフックしてドライバログを記録 |
| `autoRecord` | `false` | SteamVR 起動時から記録を開始 |
| `recordDir` | `""` | 記録先。空なら `%LOCALAPPDATA%\OpenVR-TrackingStabilizer\sessions` |

## 使い方

管理画面: SteamVR を起動した状態で `build\tools\ots-overlay\Release\ots-overlay.exe` を一度起動すると、
SteamVR のダッシュボードに「Tracking Stabilizer」が追加され、以後は SteamVR と一緒に起動する。

```powershell
.\build\tools\ots-cli\Release\ots-cli.exe status
.\build\tools\ots-cli\Release\ots-cli.exe protocol occlude --target right_hand --record
python tools\analysis\otsrec.py <session.otsrec>
python tools\analysis\plot_session.py <session.otsrec>
```

フィルタの検証（Phase 0 の全記録を再生して合格基準を表示）:

```powershell
.\build\tests\Release\filter_test.exe
.\scripts\replay-all.ps1                          # 既定値
.\scripts\replay-all.ps1 -Set "probation=0.5"     # パラメータを変えて比較
```

## SteamVR での自動検証

HMD なしで、ビルドしたドライバを本物の SteamVR（vrserver）に読み込ませて確かめる。普段の SteamVR は終了しておく。

```powershell
.\scripts\steamvr-debug.ps1             # 検証（約 45 秒）。すべて許容範囲なら終了コード 0
.\scripts\steamvr-debug.ps1 -NoFilter   # 補正をオフにして、故障がそのまま出ることを見る
.\scripts\steamvr-debug.ps1 -Window     # コンポジターと管理画面も起動し、Enter で終わる
```

仮想の HMD・コントローラー 2 台・トラッカー 3 台（腰、両足）・ベースステーション 2 台が、歩きながら
26 秒周期でロスト、飛び去り、更新停止、ジャンプ、ずれていく故障を順に起こす（`tools/ots-testdriver/Scenario.h`）。
`ots-vrcheck` がゲームと同じ方法で位置を読み、本当の位置と比べる。

設定・ログ・ドライバの登録は `build/steamvr-debug/` に分けてあり、普段の SteamVR の設定は読み書きしない。
終了時に止めるのは、このスクリプトが起動したプロセスだけ。

| `build/steamvr-debug/` | 内容 |
|---|---|
| `positions.csv` | 周期内の時刻、デバイス、有効か、出力の位置、本当の位置 |
| `driver-log.json` | 補正の状態遷移 |
| `logs/` | SteamVR のログ |
| `frames.txt` | `-Window` のときの管理画面のフレームレートと、処理ごとの時間（平均 / 最大、ms） |

本物の Lighthouse の光学系や IMU は再現していないので、実機での確認の代わりにはならない。

## 身体モデル

ロスト中の手・腰・足の推定と、体から離れた値の補正。どれも既定はオフ。

- 腰・足・離れた値: [docs/body-model.md](body-model.md)
- 手: [docs/hand-model.md](hand-model.md)
- IMU の回転: [docs/imu.md](imu.md)
