# lightweight-nav-stack

Nav2 パッケージ（`nav2_*`）に依存しない、差動 2 輪ロボット向けの軽量ウェイポイント走行スタック `lightnav`（ROS 2 Jazzy / RoboStack、osx-arm64 と linux-64）。

仕様: [Issue #1](https://github.com/RoboCupper-tsukuchallebu/lightweight-nav-stack/issues/1)、自己位置推定: [Issue #2](https://github.com/RoboCupper-tsukuchallebu/lightweight-nav-stack/issues/2)

```
pixi run build
pixi run test
pixi run lint
```

ロボット（X13）は Docker で動かす（Issue #35、詳細は CLAUDE.md の「Docker」）:

```
docker build -f docker/Dockerfile -t lightnav:local .                                  # build（ビルド機で）
docker build -f docker/Dockerfile --target test -t lightnav:test . && docker run --rm --shm-size=1g lightnav:test   # test
LIGHTNAV_BUILD_HOST=... LIGHTNAV_ROBOT_HOST=... scripts/deploy.sh [git-ref]          # deploy（ssh の宛先。Mac で）
LIGHTNAV_BUILD_ON=robot LIGHTNAV_ROBOT_HOST=... scripts/deploy.sh [git-ref]           # ビルド機が使えないとき: ロボット PC でビルド（注意は docker/README.md）
LIGHTNAV_BUILD_ON=robot LIGHTNAV_ROBOT_HOST=... scripts/deploy.sh --dry-run [git-ref] # 動きを確かめる（ssh・docker は使わない。git fetch origin はする。作業ツリーはきれいに）
```

ライセンス: Apache-2.0

[Lightnav 学習ガイド](https://robocupper-tsukuchallebu.github.io/lightweight-nav-stack/)では、図と計算例でアルゴリズムを学べます。Markdown の本文は [docs/learn/algorithms.md](docs/learn/algorithms.md)、実機の使い方とパラメータは [運用ガイド](docs/guide/lightnav-guide.md) にあります。

ドキュメントは MkDocs Material で作ります。ROS を含まない専用の pixi 環境で確認できます。

```sh
pixi run --locked -e docs docs-build  # リンクと構成を確認して site/ に出力
pixi run --locked -e docs docs-serve  # http://127.0.0.1:8000/ でプレビュー
```

Pull Request では GitHub Actions がサイトをビルドします。`develop` にマージすると、同じ Actions が GitHub Pages に公開します。

障害物監視の死角と記憶の設定は [lightnav_obstacle_monitor の README](src/lightnav_obstacle_monitor/README.md) を参照。LiDAR 高さ 0.66 m、最下段 −30.67° の地面の死角は約 1.12 m、ドライバの min_range は 0.4 m（2026-12-03 に 0.9 m から下げた。tsukuchalle_drivers PR #47）。

走りながらパッドのボタンで waypoint を登録（RB）・取り消し（LB）する `gamepad_waypoints` は [lightnav_mission の README](src/lightnav_mission/README.md) と [docker/README.md](docker/README.md) を参照（Issue #109）。

パッドの Y で mission を一時停止し、X で手動区間（`arrival_action: manual`）から自動に戻す `gamepad_mission_buttons` も同じ 2 つの README を参照（Issue #108）。
