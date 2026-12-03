# hwt905_rs485_driver

## 磁気データの補正

`wit_mag_corrector`はIMU読み取りとは別プロセスで`/wit/mag`を購読し、
各軸を`(raw - bias) * scale`で補正して`/wit/mag_corrected`へ発行する。
header・frameは入力を引き継ぎ、共分散は軸ごとのscaleで変換する。
ドライバが出力する磁気値の単位はraw register値で、Teslaではない。
方位offset・傾斜補償は磁気ベクトルに適用しない。

Patasmonkeyでは`pm_bringup`から起動し、車体取付け後に推定した暫定値を
`pm_config/config/hwt905_mag_calibration.yaml`に保存する。静止水平面で
求めた値であり、z bias、回転中や傾斜・実走行は未検証である。生値を残して
後から再評価できるよう、mission bagには生・補正済みの両方を記録する。

## 現行構成の取得上限を検証する

### serial/USB転送の時間分解

`tools/trace_hwt905_transport.py --output /tmp/wit_transport_unique`はMODDELAY
3000/2000/1000 usで、reset buffer・write・flush・先頭byte受信待ち・残り受信を
測ります。既存modbus_tkのCRC/応答検査は保持し、probeだけでflushあり/なしを比較します。
通常driverは変更しません。先頭byte時刻はホスト受信時刻で、wire上の到着時刻ではありません。
既存IMU/recordingを停止して実行し、元MODDELAYへ復元されるまで接続を維持してください。

USB転送を管理者が取得する場合、以下をJetsonの端末から実行します。

```bash
sudo modprobe usbmon
sudo python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/collect_hwt905_usbmon.py \
  --output /tmp/wit_usbmon_unique --iterations 300
```

これはttyUSB0のsysfs親からCH341(1a86:7523)のbus/deviceを特定し、そのdeviceの
イベントだけusbmon.txtへ保存します。他USB機器のpayloadは保存しません。
probeも自動実行し、MODDELAYを一時比較して元値へ戻します。SAVEは送りません。
outputは未作成ディレクトリを指定してください。管理者による実行が必要ですが、
パスワードを共有する必要はありません。スクリプト自身はmoduleロードや権限変更をしません。
USB取得だけrootで行い、センサprobeはsudo実行元ユーザー（または`--probe-user nvidia`）へ
権限を落として実行します。pyserial/modbus_tkがuser-siteへインストールされている場合も
rootへの再インストールは不要です。新しく作った結果directoryだけをprobeユーザー所有に
し、既存workspace・deviceの権限は変更しません。試験前に依存importを確認します。
moduleがない場合はエラーで停止します。停止・例外時も自身のprobeとcaptureだけを停止します。
正常終了後はtrace/summary.jsonのrestoredと復元値を確認してください。
USB転送時刻でも、センサとUSB-RS485内部の遅延を完全に分離できるとは限りません。

### 応答遅延3000/2000/1000 usの一時比較

`tools/compare_hwt905_moddelay.py`は上限試験CLIを再利用し、3条件で通常と同じ
12レジスタ取得とROSの100/200 Hz指定を各2回比較します。
KEYとMODDELAYだけをModbus FC6で書き、設定値を読み戻します。SAVEコマンドは
送らず、正常終了・例外終了とも最後に元のMODDELAYへ復元を試みます。
センサ設定を変更する試験なので、既存IMU nodeとrecordingを停止してから実行してください。

```bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/compare_hwt905_moddelay.py \
  --output /tmp/wit_moddelay_unique_trial --repeats 2 --duration 15
```

Foxy→ros2_wsをsourceしてから実行し、SSH接続を最後まで維持します。
comparison.jsonの`restored=true`と`restored_moddelay_us`を確認してください。
電源断・SIGKILL・接続断などで復元できなかった場合、通常運用を再開せず、
実機のMODDELAYを読み取り確認して元の値へ戻してください。
今回のCLIは1000〜3000 usだけを許可し、baud・校正設定・モータには触れません。
この単体試験はmission_bagや画像を含む全系統の負荷試験とは別です。

`tools/measure_hwt905_max_rate.py`は既存のModbus benchmarkと周期診断解析を
再利用し、1/3/6/12レジスタの無制限読取とROSドライバの指定周波数を比較します。
センサのbaud/RRATE/BANDWIDTH/MODDELAYは書き換えません。既存IMU nodeと
bag/車両launchを停止し、serialへの二重接続を避けてください。

```bash
source /opt/ros/foxy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/measure_hwt905_max_rate.py \
  --output /tmp/wit_max_unique_trial --ros --iterations 1000 --repeats 2 --duration 20
```

出力先は未作成ディレクトリを指定します。CSVとsummary.jsonに通信時間、
指定Hz、読み取り成功率、driverの周期内訳を保存します。ROS試行は既存の
`recover_small_overrun=true`を明示して、100/125/150/200 Hzを各2回測定します。
ROS期間はprocess起動から停止要求までの秒数で、node初期化の待機も含みます。
終了時は実nodeのPIDへSIGINTを送り、CSV保存と終了を待ちます。
終了timeout時は次の試行を開始しません。ROSを使わない通信測定だけなら
`--ros`を省略できます。モータ制御nodeは起動しません。

1/3/6レジスタは取得量比較であり、通常の12レジスタ版と同じ情報量ではありません。
raw試行は変換処理を模擬しますが、ROS publishは含みません。
ROS試行のHzは読み取り・変換・publish呼び出しの成功サイクルであり、bag受信Hzでは
ありません。センサ内部の新規測定カウンタはないため、独立した新規観測がそのHzで
得られると証明するものではありません。静止中の同一値を「更新停止」と断定しません。

メーカーの[HWT905-RS485資料](https://m.media-amazon.com/images/I/81K9tZvs1hL.pdf)
には最大200 Hzとありますが、RS485は読取量とユーザーの読取頻度に依存するという
注記があります。現行環境の測定値と、機器仕様上の最大値は区別してください。

WitMotion HWT905/HWT905-485 IMU を **RS485（Modbus-RTU）** 経由で読み取り、  
ROS 2 Foxy互換の `sensor_msgs/msg/Imu` と `sensor_msgs/msg/MagneticField` をpublishするドライバです。

## 周期診断（任意有効化）

## 姿勢出力と旧yaw補正

orientationはセンサのroll/pitch/yawをradへ変換してquaternion化する。
以前のRViz表示合わせ用yaw−90度は適用しない。角速度・加速度・frame_idは
変更しない。取付回転はURDFで管理し、地球基準方位の校正とは分離する。
これは真方位精度や実機firmwareの方位規約を独立検証したことを意味しない。

旧bagには−90度補正済みの姿勢が保存されている。旧bag用プロットの＋90度を
新しい出力へ適用すると二重補正になるので、試行ごとのdriver版を確認する。

### 周期診断の利用

### 起動直後の反復試験

診断ON時はnode初期化開始、Modbus初期化完了、読み取りループ開始、最初の正常publishの単調時計時刻をCSVと同名のJSONへ保存します。OSのprocess起動からPython importまでの時間やセンサ内部の初期化完了を直接測るものではありません。
`timing_startup_seconds`（既定20秒）の先頭最大20000件を別枠に保持するため、末尾ring bufferが上限に達しても起動区間は残ります。実際に失われた行数はJSONの`lost_samples`に示します。

以下は各40秒を3回実施するコマンドです。既存launch/service/IMU nodeを停止し、同じポートへ二重アクセスしない状態にしてください。JetsonではFoxy→ros2_ws→patasmonkey_wsをsourceし、SSH制御接続を試験終了まで保持します。

```bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/run_imu_startup_trials.py --mode imu --output /tmp/wit_startup_imu
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/run_imu_startup_trials.py --mode bringup --output /tmp/wit_startup_bringup
```

出力先は存在しないディレクトリを指定してください。IMU単独ではその下にCSV/JSONを保存し、bringupでは`~/patasmonkey_ws/bags`の各試行へ保存します。bringupではvehicle_interface/teleop/GNSS/NTRIPを無効化します。IMU単独のport/baud/poll-hzはオプション指定可、bringupでは既存configを使います。
`--duration`、`--trials`、`--pause`で試験時間・回数・試行間待機を調整できます。bringupは画像bagも保存するため容量に注意してください。勝手にbagを削除することはありません。

runnerは試行専用process groupを作り、SIGINT後も子が残れば同じgroupへSIGINTを転送して終了を待ちます。終了できなければ次の試行を開始せず、PID groupを報告します。SIGKILLは使いません。OpenVINSラッパー自身の終了不備を修正する機能ではありません。

出力先の`comparison.json`には各試行の0〜5秒、5〜10秒、10〜20秒、20秒以降のHz/エラー/長い間隔の件数・最大値が入ります。区間に十分な成功サンプルがない場合や保持欠落で連続性が失われた場合、Hzはnullです。長い間隔の既定閾値は15 msで、間隔の終端を区間に割り当てます。

```bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/analyze_imu_timing.py trial1.csv trial2.csv --boundaries 5 10 20 --gap-ms 20
```

旧CSVも解析できますが、JSONのない旧記録では最初の読み取り時刻を基準にするためnode起動前後の待機時間は復元できません。

通常は`timing_diagnostics=false`で、診断CSVも追加の時刻計測も行いません。
100 Hz未達の原因を調べるときだけ次のように起動します。既存のIMUノードを停止してから実行してください。同じserial portへ二重接続しないでください。

```bash
ros2 launch hwt905_rs485_driver hwt905_imu.launch.py timing_diagnostics:=true timing_csv:=/tmp/wit_timing_trial.csv
```

Ctrl+Cで正常終了するとCSVを保存します。空の保存先では`/tmp/wit_timing_<日時>.csv`を自動採番します。既存ファイルは上書きしません。直接nodeを起動する場合も`--ros-args -p timing_diagnostics:=true -p timing_csv:=/tmp/wit_timing_trial.csv`が使えます。

```bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/analyze_imu_timing.py /tmp/wit_timing_trial.csv
```

診断中は最後の`timing_max_samples`件（既定60000件、100 Hzで約10分）をメモリ保持します。上限を超えた古い行は破棄し、CSVと集計の`evicted_samples`で件数を明示します。読み取り中のディスクI/Oを避けますが、時刻取得・行生成自体の小さな負荷は残ります。SIGKILLや電源断では保存されません。

CSVの時刻はROS時刻ではなく単調時計の秒です。以下の時間値はmsです。

- `start_interval_ms`: 読み取り開始の間隔。センサ内部の測定周期やbag受信間隔とは異なります。
- `wake_lateness_ms`: 予定された読み取り開始からの遅れ。OSスケジューリングやsleepの遅延などを含みます。
- `read_ms`: Modbus executeの所要時間。USB/serial送受信、センサ応答待ち、Python処理を含み、個別要因を分離する値ではありません。
- `conversion_ms`: 読み取ったレジスタの単位変換、quaternion、ROSメッセージ設定まで。
- `publish_ms`: IMUと磁気のpublish呼び出し時間。購読側での受信完了は測定しません。
- `processing_ms`: 読み取り開始からpublish完了まで。
- `deadline_overrun_ms` / `deadline_missed`: 次周期の予定時刻を超えた時間／超過判定。位相回復ONの場合、小さな超過では基準をリセットしません。

読み取りエラーの行は`status=read_error`で、未実行の変換・publish・deadline判定は空欄です。エラー時の100 ms待機は次の開始間隔へ反映されます。集計は平均・中央値・p95・p99・最大値を出し、保持区間内の成功サイクル周波数も示します。

通常OSで厳密な10 ms周期を保証する機能ではありません。

## 固定FC3読取りの実験

USB受信完了と通常ノードの復帰を比較する際は、管理者が
`sudo python3 tools/capture_wit_usbmon_passive.py --output /tmp/wit_passive --seconds 600`
で受動監視できます。CH341のイベントだけを保存し、センサのopen・設定書込み・
ROS起動は行いません。別途通常ノードを起動して測定する方式です。Ctrl+Cで正常終了します。
保存先は新規ディレクトリである必要があります。カーネルのusbmonが利用可能であることが
前提です。ホストのread復帰時刻を別に測り、usbmonの時計との対応・取引の対応付けを
確認してから差分を計算してください。監視自体のCPU/I/O負荷はゼロではありません。

`tools/analyze_usb_read_wakeup.py <trial-directory> <capture-directory> --output <new-directory>`
は、試験専用serialログの`read`復帰時刻とUSB応答を、時刻と全29byteの内容で照合します。
trial-directoryには`serial_*.csv`と`stages.json`、capture-directoryには
`usbmon.txt`と`capture.json`が必要です。Linux 5.10のtext版usbmonは秒の下位12bitを
使用するため4096秒周期として復元します。未対応件数は必ず結果で確認してください。
各条件の最初10秒とwarmup条件は除外します。出力レートはread開始間隔であり、
bag保存レートではありません。USB→read時間はTTY処理・スケジューラ・Python復帰を
含み、純粋なOSスケジューラ待ちだけを示す値ではありません。

追加の切り分けには`tools/probe_response_scaling.py --output /tmp/wit_scaling`を使えます。
1/3/6/12レジスタと要求前休止0/10/20 msの12条件を交互に測定し、
CSVと集計JSONを保存します。設定書込みは行わず、通常ノードにも影響しません。
既存IMUノードを停止してから実行してください。休止時間は読取り時間に含めません。
短い応答は通常運用の全データを取得しないため、あくまで通信診断です。

`tools/compare_fixed_fc3.py`は、通常の`modbus_tk`と、12レジスタ読取り専用の
`fixed_fc3.py`をA/B/B/Aの順で比較する実験用スクリプトです。通常ノードには
組み込んでいないため、既存の運用動作は変わりません。要求フレームを事前生成し、
CRCをテーブル計算しますが、応答のCRC・slave・function・長さ検査は維持します。
flushやバッファリセットは従来と同じです。センサ設定の書込みは行いません。

既存IMUノードを停止し、同じポートを他のプロセスが開いていない状態で実行します。
baudは230400、slaveは80、開始レジスタは52、個数は12に固定しています。

```bash
python3 ~/ros2_ws/src/hwt905_rs485_driver/tools/compare_fixed_fc3.py \
  --iterations 1000 --output /tmp/wit_fixed_fc3_comparison
```

保存先は新規ディレクトリである必要があります。各条件で50回のウォームアップ後、
CSVと`summary.json`を保存します。要求を100 Hzに制限せず連続実行する通信比較であり、
ROS publishやbag記録の性能試験ではありません。残余時間は総時間からserial処理時間を
引いた近似値で、純粋なCPU時間ではありません。

2026-10-15のJetson単体試験では、平均読取り時間は従来7.238 ms、実験実装7.144 ms
でした。約0.094 msの短縮に留まり、約6.8 msの先頭データ到着待ちは短縮しませんでした。
各方式2000回の測定で通信エラーは0件でした。この結果だけでは高負荷時の100 Hz達成を
保証できず、通常ドライバの置換は行っていません。

## 周期制御の比較検証

`recover_small_overrun`（既定false）はA/B用設定です。trueでは1周期未満の
deadline超過で絶対時刻の基準を保持し、次の実測の余裕で位相を回復します。
1周期以上の超過・通信エラーでは基準をリセットして過大なcatch-upを防ぎます。
センサ値を複製して100Hzに見せる機能ではなく、取得間隔の揺らぎは残ります。
`timing_diagnostics:=true`で起動・定常区間・短い取得間隔を含めて比較してください。

### 通常配信のタイムスタンプ

`timestamp_mode` の既定値は `read_midpoint` です。12レジスタのModbus読み取りを
実行する直前と、応答処理が完了した直後のROS時計を平均し、同じ応答から作る
`/wit/imu` と `/wit/mag` に同じ `header.stamp` を付けます。この中点はホストから
求めた近似値です。センサ内部で測定値が確定した時刻とはずれが残ります。
従来の変換完了後の時刻に戻す場合は、起動時に `timestamp_mode: post_conversion` を
ROSパラメータYAMLで指定してください。このパッケージ単独のlaunchでは
`timestamp_mode:=post_conversion` で指定できます。

手動旋回試験では、従来時刻と比較して、通信中点・換算した内蔵時刻の両方で
OAKジャイロとのラグが約4 ms短くなりました。通信中点は通常の12レジスタ読み取りで
使えるため、通常配信に内蔵時計レジスタの取得や換算は追加していません。

### HWT905の内蔵時刻を調べる

`probe_wit_device_clock` は、通常の12レジスタ読み取りと、時刻4レジスタを
含む16レジスタ読み取りをABBA順で比較します。続いて、待ち時間を指定しない
読み取りで、現在のボーレートにおける要求・応答の上限を測ります。通常のIMUノードと
同じModbusライブラリ・周期回復方式を使います。ROS publishとbag記録を含む測定には、
通常構成での別試験が必要です。

対象ポートを使うプロセスが終了した状態で、ビルド済みの環境から実行してください。

```bash
ros2 run hwt905_rs485_driver probe_wit_device_clock \
  --output /tmp/wit_clock_probe --baud 230400 --rate 100
```

試行ごとのCSVに要求・応答の単調時計とOS時刻、時刻レジスタ、測定値の生レジスタを
保存します。内蔵時計が有効で前進している場合は、最初の16レジスタ試行から応答時間が
短いサンプルを時系列の複数区間から選び、通信の中点との差からオフセットと内蔵時計の
進む速さを推定します。校正に使用していない区間の残差も集計します。
年月が0の場合は、日・時・分・秒・ミリ秒を相対時刻として扱います。試行中に時刻が逆行
した場合や、Jetsonと比べて時計の進み方が大きく異なる場合は換算しません。
換算値は `aligned_os_ns` に入り、元データと並べて比較できます。換算残差には通信
遅延の非対称性が含まれます。物理的な測定時刻との一致やGNSS同期状態を推定する機能は
ありません。診断はFC3の読み取りで実施し、センサ時計・ボーレート・ROSトピックを変更しません。

### 手動旋回でWitとOAKの時刻付けを比較する

WitとOAK-D S2を同じ剛体に固定し、車両制御やCoreを起動せずに実行します。
通常のWitノードやOAKドライバが残っている場合は先に停止してください。
OAKには既存の `oakd_vio_rgbd_node` とジャイロの診断トピックが必要です。
試験CLIがOAKドライバを起動し、収録終了後に終了させます。

Jetsonにこのパッケージの変更を反映した後、Foxyをsourceしてビルドします。

```bash
source /opt/ros/foxy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select hwt905_rs485_driver
source install/setup.bash
ROS_DOMAIN_ID=87 ros2 run hwt905_rs485_driver compare_wit_imu_timestamps capture \
  "$HOME/patasmonkey_ws/bags/wit_oak_clock_$(date +%Y%m%d_%H%M%S)"
```

- 最初の15秒は静止します。CLIはWitの内蔵時刻をJetson時刻へ換算する
  オフセットと進み方を、この区間だけで推定します。
- 「今、手で1回旋回し、そのまま静止」と出たら、両センサを固定した剛体を
  手で一度回し、次の合図まで静止します。合図ごとに方向や速さを変えると、
  周期的な波形を誤って対応付ける可能性を減らせます。
- 既定では100 Hzと周期待ちなしを4回ずつ比較します。収録は約55秒です。
  起動までの待ち時間は別です。短い動作確認では `--repeats 1` を指定できます。
  合図の伝達に時間がかかる場合は `--wait-for-motion 90` を追加してください。
  静止校正後に最大90秒待機し、Witが手動旋回を検出してから比較区間を開始します。
- OAKのIMUが届かない場合は、出力先の `oak.log` を確認してください。
  試験CLIは停止時に、起動したOAKプロセスへSIGINTを送って終了を待ちます。

収録後に `comparison.json` が作成されます。旋回ごとに、角速度の大きさの
波形から、Witの従来方式と同じ変換後時刻、通信中点、換算した内蔵時刻のラグを求めます。
正のラグはWit側が同じ動きに遅い時刻を付けたことを示します。条件別にラグの中央値と
ばらつき（中央値絶対偏差）を確認できます。動き不足・欠測・相関不足の区間には
除外理由が付きます。100 Hzと周期待ちなしの両方で結果が再現するかを見てください。
比較には両IMUのフィルタ遅延も含まれます。1 msはラグ探索の刻みであり、
測定時刻の精度を意味するものではありません。

`wit.csv` に同じ測定値と3種類の時刻、`oak.csv` にOAKジャイロ値とジャイロ自身の
時刻、`capture.json` に収録区間・通信統計・時計換算結果を保存します。
`comparison.json` だけを再生成するには、収録済みディレクトリを指定します。

```bash
ros2 run hwt905_rs485_driver compare_wit_imu_timestamps analyze /path/to/wit_oak_clock_trial
```
