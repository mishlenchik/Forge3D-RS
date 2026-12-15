# Forge3D-RS · v0.9.0

[English](README.md) · [Инструкция для агента](.agents/skills/forge3d-rs/SKILL.md) · [CLI](crates/forge-cli/USAGE.md) · [Архитектура](PLAN.md)

Моделируйте, проверяйте и экспортируйте 3D-объекты из Rust, терминала или MCP-клиента. Начните со сценария сцены или GLB, измерьте зазоры до применения правок и проверьте результат на листе с несколькими ракурсами в AgX.

![Сатиновый металл и следы щетины на корпусе HELIO](docs/assets/helio_v2_satin_macro.png)

**HELIO.** Матовые мазки отличаются от сатинового металла не только цветом, но и шероховатостью.

## Собрать лампу

Нужны стабильный Rust и системный компоновщик. На Windows установите MSVC C++ Build Tools и Windows SDK. Команды выполняйте в корне проекта. После сборки добавьте `target/release` в PATH или вызывайте `./target/release/forge3d` напрямую.

```sh
cargo build --release
forge3d doctor
forge3d skill
forge3d export crates/forge-cli/examples/studio-lamp.yaml lamp.glb
forge3d render lamp.glb lamp.png 1280 960
```

Команда `forge3d preview --live lamp.glb` открывает интерактивное окно. Не закрывайте stdin. Для фонового теста IPC без окна запустите `forge3d preview --live-bench lamp.glb`.

## Winter City и декларативные сцены

В [«Полуночном маршруте № 24»](examples/winter_city_showcase.yaml) трамвай едет мимо часовой башни, мозаики с лисой и заснеженных крыш. Запускайте из корня репозитория. Для результатов выбирайте новые имена файлов.

```sh
forge3d validate examples/winter_city_showcase.yaml
forge3d render examples/winter_city_showcase.yaml north.png 1920 1200 --beauty --samples 4 --camera street
forge3d render examples/winter_city_showcase.yaml sheet.png 2240 1440 --diagnostic --label-page 1 --camera street
forge3d export examples/winter_city_showcase.yaml north.glb
forge3d preview --snapshot north.glb mural.png --camera postcard --mode albedo
```

В сцене 99 деталей, 38 104 треугольника, четыре камеры и десять источников света. В JSON-отчёте диагностического листа поле `label_pages` показывает число страниц с подписями. Меняйте `--label-page`, чтобы посмотреть остальные. Снимок альбедо читает текстуры из экспортированного GLB без открытия окна. Первая версия улицы: [winter_city_v08.yaml](examples/winter_city_v08.yaml).

В кадре учитываются высотный туман, лучи света, один отскок непрямого освещения, контактные тени, отражения и свечение ярких источников. Для скрытых поверхностей и объектов за границами кадра используется приближённая воксельная модель. GLB хранит геометрию, встроенные текстуры, перспективные камеры и источники света. Туман, отражения и постобработка в стороннем просмотрщике могут отличаться.

Для короткого примера откройте пустую папку с доступным через PATH бинарником. В [рецепте YAML](crates/forge-agent/src/mcp/example.yaml) есть поворот XYZ в градусах, фаски, небо, три вида света, именованная камера, процедурный снег и рисунок на стене. Последняя команда повторяет тот же сценарий через MCP: две картинки и GLB попадут в отдельную папку.

```sh
forge3d schema > recipe.schema.json
forge3d schema --format yaml-example > dusk.yaml
forge3d validate dusk.yaml
forge3d render dusk.yaml dusk.png 960 640 --beauty --camera street
forge3d render dusk.yaml sheet.png 1280 960 --diagnostic
forge3d export dusk.yaml dusk.glb
mkdir dusk-session
forge3d schema --format mcp-example | forge3d mcp dusk-session Dusk
```

Схема описывает последовательность команд, а не готовый меш. В MCP значение `op` становится именем инструмента, остальные поля передаются как аргументы. [Примеры YAML и MCP](.agents/skills/forge3d-rs/SKILL.md). Ссылки на детали, связи шейдеров и пути к файлам проверяются при выполнении. Глубокие пересечения остаются в `overlap_warnings`, а касания менее 5 мм попадают в `surface_contacts`. Стыки родителя и дочерней детали, а также явно прикреплённый декор не дают ложных предупреждений.

## Как сократить контекст агента

```sh
forge3d schema --list
forge3d schema --op geo_node_graph --format yaml-example > parcel.yaml
forge3d validate --preflight parcel.yaml
forge3d schema --op physics_sim --format mcp-example
```

`schema --list` кратко описывает все 26 операций. Команда `schema --op ИМЯ` выводит поля, профиль и пример. Через MCP можно запросить подсказку `forge3d_recipe` с `{"op":"physics_sim"}`. Предварительная оценка поддерживает `create_part`, `geo_node_graph`, `add_modifier`, `apply_modifier` и `physics_sim`. Поле `transaction_triangles.status` показывает, укладывается ли сцена в отдельный лимит для проверки плана. Если деталь `parcel` уже существует, передайте в `plan_scene_edit` только `{"preflight":{"op":"physics_sim","parts":["parcel"],"steps":40}}`. Предварительная оценка не строит выходной меш, не запускает решатель и не заменяет токен текущего плана. Проверьте ограничения: прогноз не гарантирует успех. Затем отправьте `commands` для просмотра и подтвердите проверенный план, передав только `planHash`.

Если у модели мало контекста, запустите `forge3d mcp --profile compact`. В списке останется восемь инструментов для справки, проверки, редактирования, рендера и экспорта. Запрос `load_toolset` с `{"op":"create_part"}` вернёт пример без запуска. Добавьте `include_schema: true`, чтобы получить все поля. Сначала проверьте `example.commands` на пустой сцене. Чтобы вернуться к обычному списку, отдельно передайте `{"profile":"core"}` и снова вызовите `tools/list`. Профиль меняет список, а не права доступа.

Для краткой сводки вызовите `inspect_scene` с `{"view":"summary"}`. Чтобы просмотреть детали по страницам, передавайте `result.next.arguments` без изменения номера ревизии. Если правка не удалась, запустите `forge3d validate --diagnostics scene.yaml`: `diagnostic.path` укажет место ошибки, а `hint` подскажет, что изменить. Проверьте `suggested_values`, прежде чем их применять. Если есть `diagnostic.suggested_patch`, он сначала проверяет исходные значения и только потом предлагает их замену. Применяйте его к копии и проверяйте результат заново. Forge3D сам правки не вносит.

Чтобы увидеть результат до применения правки, добавьте `"review_only":true,"frame":"image"` в запрос `plan_scene_edit` с массивом `commands`. Небольшой PNG из CPU Beauty придёт в сообщении MCP без записи на диск. Для текстовых моделей `"frame":"metrics"` вернёт замеры видимых деталей. Добавьте `"focus_part":"tram"`, чтобы узнать, какие детали заслоняют трамвай и какая часть его силуэта видна в кадре. См. [визуальную проверку](crates/forge-cli/USAGE.md#review-an-image-without-writing-a-file).

Чтобы найти более удачный ракурс без перемещения объектов, передайте `{"focus":"visibility","part":"tram"}` в `propose_next_action`. В ответе будет запрос на просмотр с проверкой ревизии, а не изменение сцены.

Чтобы проверить экспозицию трамвая, передайте `{"focus":"exposure","camera":"street","part":"tram","include_image":true}` в `propose_next_action`. Движок измерит яркость видимой части и при необходимости сравнит варианты экспозиции. Предложенный вызов покажет кадр без изменения сцены или текущего плана. Кадр с выбранной экспозицией вернётся в `content[1]`, даже если геометрия не проходит строгую проверку. Это только предпросмотр, не разрешение на правку.

В [примере с подвешенной тканью](examples/hanging_sleeve.yaml) кривая Безье двигает две закреплённые точки рукава, рядом падает мягкое тело. Ткань намеренно открытая, поэтому проверку герметичности она не пройдёт. Для просмотра используйте `render` или `export`.

## От импорта GLB до анимации

![Импорт, исправление сетки, петли у суставов и движение Barramundi Fish](docs/assets/stage7_dirty_glb_gauntlet.png)

В [модель Microsoft](NOTICE) намеренно внесли дефекты, затем исправили сетку, построили петли в местах сгиба, привязали скелет и добавили вторичное движение. После ретопологии **1 942 из 2 316 граней** стали четырёхугольниками. Проверенный GLB хранит одну позу контакта. Анимация вынесена в отдельные ролики AV1 в MP4 и WebM: 48 кадров при 24 кадрах/с.

![Текстурированная модель в позе контакта, рендер на RTX 4060](docs/assets/Stage7-Gauntlet-RTX4060.png)

### Замеры на Windows

NVIDIA GeForce RTX 4060 Laptop GPU · драйвер 610.88 · Vulkan. В обоих прогонах использовалась одна сцена из 4 446 треугольников.

| Измерение | Первый прогон | После пересборки |
| --- | ---: | ---: |
| Кадр 1600 × 1200 без окна, полное время | 411,34 мс | 379,50 мс |
| От запроса MCP до применения, p50 | 0,175 мс | 0,179 мс |
| От запроса MCP до применения, p95 | 0,312 мс | 0,295 мс |
| Доставлено правок | 128/128 | 128/128 |

В каждом прогоне отрисован один кадр: видимость рассчитывал CPU, шейдер WGSL исполнял GPU. Для IPC измеряли последовательные смещения детали на 1 мм без загрузки, отрисовки и вывода на экран. Это не FPS и не задержка дисплея.

## Подключить агента

Создайте отдельную папку с правом записи и замените оба абсолютных пути на свои. Для пакетной работы используйте `forge3d mcp`.

**[Claude Desktop](https://modelcontextprotocol.io/docs/develop/connect-local-servers)** (`claude_desktop_config.json`) и **[Cursor](https://cursor.com/docs/mcp)** (`.cursor/mcp.json`) используют этот JSON. Если `mcpServers` уже существует, добавьте в него только запись `forge3d`.

```json
{
  "mcpServers": {
    "forge3d": {
      "command": "C:/Forge3D-RS/target/release/forge3d.exe",
      "args": ["mcp", "C:/ForgeScenes", "Studio"]
    }
  }
}
```

**[Codex CLI](https://developers.openai.com/codex/mcp/)** использует TOML, а не JSON. Выполните команду **или** добавьте секцию в `~/.codex/config.toml`.

```sh
codex mcp add forge3d -- "C:/Forge3D-RS/target/release/forge3d.exe" mcp "C:/ForgeScenes" Studio
```

```toml
[mcp_servers.forge3d]
command = "C:/Forge3D-RS/target/release/forge3d.exe"
args = ["mcp", "C:/ForgeScenes", "Studio"]
```

**[Другой stdio-клиент](https://modelcontextprotocol.io/specification/latest/basic/transports)**: перенесите поля запуска в конфигурацию клиента. Передавайте по одному сообщению JSON-RPC на строку. Оставьте stdout для MCP.

```json
{"command":"/opt/forge3d/bin/forge3d","args":["mcp","/srv/forge-scenes","Studio"]}
```

Пример запроса: «Импортируй lamp.glb, отдели измеренные данные от предположений о деталях и укажи минимальную толщину стенки среди замеров. Не меняй исходник».

[MIT OR Apache-2.0](LICENSE) · [Авторы и источники](NOTICE) · [Как помочь](CONTRIBUTING.md) · [Безопасность](SECURITY.md)
