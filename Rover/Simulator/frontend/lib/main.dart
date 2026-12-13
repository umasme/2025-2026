import 'dart:ui' show AppExitResponse;
import 'dart:async';
import 'dart:math' as math;
import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'backend.dart';
import 'arena.dart';

void main() => runApp(const LunarApp());

class LunarApp extends StatelessWidget {
  const LunarApp({super.key});
  @override
  Widget build(BuildContext context) => MaterialApp(
    title: 'Lunabotics Simulator',
    debugShowCheckedModeBanner: false,
    theme: ThemeData(
      brightness: Brightness.dark,
      useMaterial3: true,
      colorScheme: const ColorScheme.dark(
        primary: orange,
        onPrimary: Color(0xff29160a),
        surface: panel,
        onSurface: Color(0xffe7ecf3),
        outline: edge,
        secondary: mint,
      ),
      scaffoldBackgroundColor: const Color(0xff0c1219),
      dividerColor: edge,
      dividerTheme: const DividerThemeData(color: edge),
      visualDensity: VisualDensity.compact,
      iconButtonTheme: const IconButtonThemeData(
        style: ButtonStyle(iconSize: WidgetStatePropertyAll(19.0)),
      ),
      filledButtonTheme: FilledButtonThemeData(
        style: FilledButton.styleFrom(
          shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(8)),
        ),
      ),
      outlinedButtonTheme: OutlinedButtonThemeData(
        style: OutlinedButton.styleFrom(
          foregroundColor: Colors.white,
          shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(8)),
        ),
      ),
    ),
    home: const Dashboard(),
  );
}

String fixed(num n, [int places = 2]) => n.toStringAsFixed(places);
String clock(int ticks) =>
    '${(ticks ~/ 6000).toString().padLeft(2, '0')}:${(ticks ~/ 100 % 60).toString().padLeft(2, '0')}.${(ticks % 100).toString().padLeft(2, '0')}';
Widget tag(String text, [Color color = muted]) => Text(
  text,
  style: TextStyle(
    color: color,
    fontSize: 11,
    fontWeight: FontWeight.w700,
    letterSpacing: 1.2,
  ),
);
const gap = SizedBox(width: 10, height: 10);
Widget card(Widget child) => Container(
  decoration: BoxDecoration(
    color: panel,
    borderRadius: BorderRadius.circular(12),
    border: Border.all(color: edge),
  ),
  padding: const EdgeInsets.all(14),
  child: child,
);
Widget value(String name, String text, [Color color = Colors.white]) => Padding(
  padding: const EdgeInsets.symmetric(vertical: 4),
  child: Row(
    children: [
      Text(name, style: const TextStyle(color: muted, fontSize: 13)),
      const Spacer(),
      Flexible(
        flex: 3,
        child: Text(
          text,
          textAlign: TextAlign.end,
          style: TextStyle(
            fontSize: 13,
            color: color,
            fontWeight: FontWeight.w600,
            fontFeatures: const [FontFeature.tabularFigures()],
          ),
        ),
      ),
    ],
  ),
);
Widget tool(String name, IconData icon, VoidCallback? action) =>
    IconButton(tooltip: name, icon: Icon(icon), onPressed: action);
Widget section(String title, List<Widget> rows) => Padding(
  padding: const EdgeInsets.only(bottom: 10),
  child: card(
    Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [tag(title), gap, ...rows],
    ),
  ),
);

class Dashboard extends StatefulWidget {
  const Dashboard({super.key});
  @override
  State<Dashboard> createState() => _DashboardState();
}

class _DashboardState extends State<Dashboard> {
  late final Backend host;
  late final AppLifecycleListener life;
  final camera = TransformationController();
  final held = <String>{};
  Json? latest;
  String? error, placing;
  int selected = -1;
  bool editing = false, grid = true, trail = true, sensors = true;
  List<Json> draft = [];
  int? applying;
  double? seek;
  bool get running => latest?['state'] == 'running';
  bool get manual => latest?['scenario'] == 'Manual';
  @override
  void initState() {
    super.initState();
    host = Backend(receive, (message) {
      if (mounted) setState(() => error = message);
    });
    life = AppLifecycleListener(
      onInactive: clear,
      onHide: clear,
      onExitRequested: () async {
        await host.close();
        return AppExitResponse.exit;
      },
    );
    HardwareKeyboard.instance.addHandler(key);
    host.start();
  }

  void notify(String message) {
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(
        SnackBar(
          content: SelectableText(
            message,
            style: const TextStyle(color: Colors.black),
          ),
        ),
      );
  }

  void receive(Json msg) {
    if (!mounted) return;
    if (msg['error'] != null) notify(msg['error']);
    if (msg['file'] != null) notify('Saved  ${msg["file"]}');
    setState(() {
      if (msg['type'] == 'ack' && msg['request'] == applying) {
        editing = false;
        selected = -1;
        placing = null;
      }
      if (msg['state'] != 'running') held.clear();
      latest = msg;
    });
  }

  void restart() {
    setState(() {
      latest = null;
      seek = null;
      error = null;
      editing = false;
      held.clear();
      placing = null;
      selected = -1;
    });
    host.start();
  }

  @override
  void dispose() {
    HardwareKeyboard.instance.removeHandler(key);
    life.dispose();
    camera.dispose();
    host.close();
    super.dispose();
  }

  void clear() {
    if (held.isNotEmpty) {
      held.clear();
      host.send('controls', {'keys': []});
    }
    if (manual && running) host.send('pause');
  }

  bool key(KeyEvent event) {
    final k = event.logicalKey;
    if (editing) {
      if (k == LogicalKeyboardKey.delete && event is KeyDownEvent) remove();
      return k == LogicalKeyboardKey.delete;
    }
    if (!running) return false;
    if (k == LogicalKeyboardKey.space) {
      if (event is KeyDownEvent) {
        held.clear();
        host.send('stop');
      }
      return true;
    }
    final name = k.keyLabel.toLowerCase();
    if (!manual || !const {'a', 's', 'd', 'w', 'q', 'e'}.contains(name))
      return false;
    if (event is KeyRepeatEvent) return true;
    if (event is KeyUpEvent) {
      held.remove(name);
    } else {
      held.add(name);
    }
    host.send('controls', {'keys': held.toList()});
    return true;
  }

  void edit() {
    if (running) host.send('pause');
    setState(() {
      editing = !editing;
      selected = -1;
      placing = null;
      applying = null;
      camera.value = Matrix4.identity();
      draft = [for (final item in latest!['items']) Json.from(item)];
    });
  }

  void remove() {
    if (selected >= 0)
      setState(() {
        draft.removeAt(selected);
        selected = -1;
      });
  }

  int hit(Offset position) =>
      draft.indexWhere((o) => (spot(o) - position).distance <= d(o['r']) + .04);
  void pick(Offset position) {
    setState(() {
      if (placing == null) {
        selected = hit(position);
        return;
      }
      draft.add({
        'kind': placing,
        'x': position.dx,
        'z': 5 - position.dy,
        'r': placing == 'rock' ? .175 : .225,
      });
      selected = draft.length - 1;
      placing = null;
    });
  }

  Widget editor() {
    final item = selected >= 0 ? draft[selected] : null;
    final rock = item?['kind'] == 'rock';
    return ListView(
      children: [
        section('ARENA EDITOR', [
          const Text(
            'Choose an object, then click the map. Drag an object to move it.',
          ),
          gap,
          for (final kind in ['rock', 'crater'])
            OutlinedButton.icon(
              onPressed: () => setState(() {
                placing = placing == kind ? null : kind;
              }),
              icon: Icon(placing == kind ? Icons.check : Icons.add),
              label: Text(kind == 'rock' ? 'Boulder' : 'Crater'),
            ),
          if (item != null) ...[
            const Divider(height: 28),
            tag('SELECTED  /  ${rock ? "BOULDER" : "CRATER"}', mint),
            value('X / Z', '${fixed(item["x"])} / ${fixed(item["z"])} m'),
            value('Diameter', '${fixed(d(item["r"]) * 200, 1)} cm'),
            Slider(
              min: rock ? .15 : .20,
              max: rock ? .20 : .25,
              divisions: 10,
              value: d(item['r']),
              onChanged: (v) => setState(() => item['r'] = v),
            ),
            TextButton.icon(
              onPressed: remove,
              icon: const Icon(Icons.delete_outline),
              label: const Text('Remove object'),
            ),
          ],
          const Divider(height: 28),
          value(
            'Boulders',
            '${draft.where((o) => o["kind"] == "rock").length}',
          ),
          value(
            'Craters',
            '${draft.where((o) => o["kind"] == "crater").length}',
          ),
          gap,
          const Text(
            'Applying edits resets the run and clears the previous recording.',
            style: TextStyle(color: muted),
          ),
          gap,
          FilledButton(
            onPressed: running
                ? null
                : () {
                    applying = host.send('reset', {'items': draft});
                  },
            child: const Text('Apply & reset'),
          ),
          TextButton(onPressed: edit, child: const Text('Cancel')),
        ]),
      ],
    );
  }

  Widget telemetry(Json data) {
    final pose = data['pose'], m = data['material'], sens = data['sensors'];
    final summary = data['checks'];
    final controller = data['controller'];
    final estimate = controller?['estimate'];
    final endReason = summary?['controller']?['end_reason'];
    final rpm = sens['rpm'] as List;
    return ListView(
      children: [
        section('ROVER POSE', [
          Row(
            children: [
              for (final a in ['x', 'z', 'yaw'])
                Expanded(
                  child: Column(
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      tag(a == 'yaw' ? 'YAW' : '${a.toUpperCase()}  m', blue),
                      Text(
                        a == 'yaw'
                            ? '${fixed(d(pose[a]) * 180 / math.pi, 1)}°'
                            : fixed(pose[a]),
                        style: const TextStyle(
                          fontSize: 21,
                          fontWeight: FontWeight.w600,
                        ),
                      ),
                    ],
                  ),
                ),
            ],
          ),
          gap,
          value('Velocity', '${fixed(data["speed"], 3)} m/s'),
          value(
            'Contacts',
            '${data["contacts"]}',
            data['contacts'] == 0 ? mint : orange,
          ),
        ]),
        if (controller != null)
          section('UMRS  /  CLOSED LOOP', [
            value('Mode', controller['mode'] ?? 'Ready', mint),
            if (estimate != null) ...[
              value(
                'Estimated X / Z',
                '${fixed(estimate["x"])} / ${fixed(estimate["z"])} m',
                blue,
              ),
              value('Position error', '${fixed(controller["error_m"], 3)} m'),
              value(
                'Localization',
                controller['localization'] == ''
                    ? 'Waiting'
                    : controller['localization'],
              ),
            ],
            if (data['scenario'] == 'UMRS mission') ...[
              gap,
              const Text(
                'Preset 1 targets (6.80, 2.57) m. The 2027 berm center is (5.38, 0.90) m.',
                style: TextStyle(fontSize: 12, color: muted),
              ),
            ],
            if (endReason != null ||
                (controller['status'] ?? '').isNotEmpty) ...[
              gap,
              Text(
                endReason ?? controller['status'],
                style: TextStyle(
                  fontSize: 12,
                  color: summary?['result'] == 'FAIL' ? orange : Colors.white,
                ),
              ),
            ],
          ]),
        section('DRIVETRAIN  /  RPM', [
          for (int i = 0; i < 5; i++)
            Padding(
              padding: const EdgeInsets.symmetric(vertical: 4),
              child: Row(
                children: [
                  tag('M${i + 1}'),
                  gap,
                  Expanded(
                    child: LinearProgressIndicator(
                      value: (d(rpm[i]).abs() / (i == 4 ? 1120 : 400)).clamp(
                        0.0,
                        1.0,
                      ),
                      color: i == 4 ? orange : mint,
                      backgroundColor: edge,
                      borderRadius: BorderRadius.circular(4),
                      minHeight: 5,
                    ),
                  ),
                  SizedBox(
                    width: 58,
                    child: Text(fixed(rpm[i], 0), textAlign: TextAlign.end),
                  ),
                ],
              ),
            ),
        ]),
        section('EXCAVATION', [
          value('Tool depth', '${fixed(sens["depth_cm"], 1)} cm'),
          value('Actuator ADC', '${sens["adc"]}'),
          value('Belt travel', '${fixed(sens["belt_cm"], 1)} cm'),
          value('Payload', '${fixed(m["load_l"], 1)} / 20 L'),
          gap,
          LinearProgressIndicator(
            value: d(m['load_l']) / 20,
            color: orange,
            backgroundColor: edge,
          ),
          gap,
          value('Scored berm', '${fixed(m["scored_l"], 2)} L', mint),
          value('Outside target', '${fixed(m["outside_l"], 2)} L'),
        ]),
        section('PERCEPTION', [
          value(
            'Rear camera',
            sens['perception']?['localization_mode'] ?? 'Waiting',
          ),
          value(
            'Depth hits',
            '${sens["perception"]?["obstacles"]?.length ?? 0} / 16',
          ),
          value(
            'Pitch / Roll',
            '${fixed(sens["imu_deg"][1], 1)}° / ${fixed(sens["imu_deg"][2], 1)}°',
          ),
        ]),
        if (summary != null)
          section('VALIDATION  /  ${summary["result"]}', [
            for (final e in (summary['checks'] as Map).entries)
              value(e.key, e.value ? 'PASS' : 'FAIL', e.value ? mint : orange),
            value('Distance', '${fixed(summary["distance_m"])} m'),
            value('Penalty', '${summary["penalty"]}'),
          ]),
        section('CAN MONITOR', [
          value('Recorded frames', '${data["count"]}'),
          for (final f in data['frames'])
            Text(
              '${f["id"]}  ${f["data_hex"]}',
              style: TextStyle(
                fontFamily: 'monospace',
                fontSize: 12,
                height: 1.7,
                color: f['direction'] == 'command' ? orange : blue,
              ),
            ),
        ]),
        section('EVENTS', [
          if (data['events'].isEmpty)
            const Text('No violations', style: TextStyle(color: mint)),
          for (final e in data['events'])
            Text('${clock(e["tick"])}   ${e["event"]}'),
        ]),
      ],
    );
  }

  Widget viewport(Json data) {
    final items = editing ? draft : List<Json>.from(data['items']);
    return LayoutBuilder(
      builder: (context, c) {
        final w = math.min(c.maxWidth, c.maxHeight * 6.88 / 5);
        final scale = w / 6.88;
        return Center(
          child: SizedBox(
            width: w,
            height: w * 5 / 6.88,
            child: InteractiveViewer(
              transformationController: camera,
              maxScale: 5,
              panEnabled: !editing,
              scaleEnabled: !editing,
              child: Listener(
                onPointerDown: editing
                    ? (e) => pick(e.localPosition / scale)
                    : null,
                onPointerMove: editing
                    ? (e) {
                        if (selected < 0) return;
                        final p = e.localPosition / scale;
                        setState(() {
                          draft[selected]['x'] = p.dx;
                          draft[selected]['z'] = 5 - p.dy;
                        });
                      }
                    : null,
                child: CustomPaint(
                  painter: Arena(data, items, selected, grid, sensors, trail),
                  child: const SizedBox.expand(),
                ),
              ),
            ),
          ),
        );
      },
    );
  }

  Future<void> chooseSeed(int seed) async {
    var number = seed;
    final result = await showDialog<int>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Generate arena'),
        content: TextFormField(
          initialValue: seed.toString(),
          autofocus: true,
          decoration: const InputDecoration(labelText: 'Layout seed'),
          inputFormatters: [
            FilteringTextInputFormatter.digitsOnly,
            LengthLimitingTextInputFormatter(9),
          ],
          onChanged: (text) => number = int.tryParse(text) ?? seed,
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context),
            child: const Text('Cancel'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(context, number),
            child: const Text('Generate & reset'),
          ),
        ],
      ),
    );
    if (mounted && result != null)
      host.send('reset', {'randomize': true, 'seed': result});
  }

  Widget toolbar(Json s) {
    final canStart = ['ready', 'paused'].contains(s['state']) && !editing;
    final canReset = !running && !editing;
    return SingleChildScrollView(
      scrollDirection: Axis.horizontal,
      child: Row(
        children: [
          DropdownButtonHideUnderline(
            child: DropdownButton<String>(
              value: s['scenario'],
              items: [
                for (final name in s['scenarios'])
                  DropdownMenuItem<String>(value: name, child: Text(name)),
              ],
              onChanged: canReset
                  ? (name) => host.send('reset', {'scenario': name})
                  : null,
            ),
          ),
          const SizedBox(width: 22),
          FilledButton.icon(
            onPressed: canStart ? () => host.send('start') : null,
            icon: const Icon(Icons.play_arrow),
            label: Text(s['state'] == 'paused' ? 'Resume' : 'Start'),
          ),
          tool('Pause', Icons.pause, running ? () => host.send('pause') : null),
          tool(
            'Stop',
            Icons.stop,
            !editing && (running || s['state'] == 'paused')
                ? () => host.send('stop')
                : null,
          ),
          tool(
            'Single tick',
            Icons.skip_next,
            canStart ? () => host.send('step') : null,
          ),
          tool(
            'Reset',
            Icons.replay,
            canReset ? () => host.send('reset') : null,
          ),
          gap,
          DropdownButtonHideUnderline(
            child: DropdownButton<double>(
              value: d(s['rate']),
              items: [
                for (final v in <double>[.1, .25, .5, 1, 2, 5, 10])
                  DropdownMenuItem(
                    value: v,
                    child: Text('${v % 1 == 0 ? v.toInt() : v}×'),
                  ),
              ],
              onChanged: (v) => host.send('rate', {'rate': v}),
            ),
          ),
          const SizedBox(width: 20),
          OutlinedButton.icon(
            onPressed: edit,
            icon: const Icon(Icons.tune),
            label: Text(editing ? 'Cancel edits' : 'Edit arena'),
          ),
          gap,
          OutlinedButton.icon(
            onPressed: canReset
                ? () => host.send('reset', {
                    'randomize': true,
                    'seed': s['seed'] + 1,
                  })
                : null,
            icon: const Icon(Icons.shuffle),
            label: const Text('Randomize'),
          ),
          tool(
            'Choose seed',
            Icons.numbers,
            canReset ? () => chooseSeed(s['seed']) : null,
          ),
          tool(
            'Restore default arena',
            Icons.settings_backup_restore,
            canReset ? () => host.send('reset', {'default': true}) : null,
          ),
        ],
      ),
    );
  }

  Widget timeline(Json data) {
    final tick = data['recorded'] as int? ?? data['tick'] as int,
        limit = data['limit'] as int;
    final shown = seek?.toInt() ?? data['tick'] as int;
    final recordedRange =
        tick > 0 && ['completed', 'stopped'].contains(data['state']);
    return card(
      Column(
        children: [
          Row(
            children: [
              tag(data['replay'] == null ? 'SIMULATION TIME' : 'REPLAY', mint),
              gap,
              Text('${clock(shown)}  /  ${clock(limit)}'),
              const Spacer(),
              tag('TICK  $shown'),
            ],
          ),
          Slider(
            min: 0,
            max: (recordedRange ? tick : limit).toDouble(),
            value: shown.toDouble(),
            onChanged: running || editing || tick == 0
                ? null
                : (n) => setState(() => seek = n.clamp(1, tick).toDouble()),
            onChangeEnd: (n) {
              host.send('seek', {'tick': n.round().clamp(1, tick)});
              setState(() => seek = null);
            },
          ),
          Align(
            alignment: Alignment.centerLeft,
            child: Text(
              manual
                  ? 'W A S D   Drive      Q   Excavate      E   Deposit      Space   Stop'
                  : data['controller'] != null
                  ? 'Rust UMRS  •  50 Hz     /     Blue ring = estimated position     /     Space to stop'
                  : 'Scripted inputs    /    100 Hz physics    /    In-memory CAN    /    Ideal profile',
              style: const TextStyle(color: muted, fontSize: 12),
            ),
          ),
        ],
      ),
    );
  }

  Widget body(Json s) {
    final replay = s['replay'];
    final data = replay == null
        ? s
        : <String, dynamic>{
            ...s,
            ...replay,
            'frames': replay['can_frames'],
            'recorded': s['tick'],
            'events': [
              for (final e in replay['events'])
                {'tick': replay['tick'], 'event': e},
            ],
            'checks': null,
          };
    return Column(
      children: [
        toolbar(s),
        gap,
        Expanded(
          child: Row(
            crossAxisAlignment: CrossAxisAlignment.stretch,
            children: [
              Expanded(
                child: Column(
                  children: [
                    Expanded(
                      child: card(
                        Column(
                          children: [
                            Row(
                              children: [
                                tag('ARTEMIS  /  2027'),
                                gap,
                                Text(
                                  '6.88 × 5 m',
                                  style: const TextStyle(color: muted),
                                ),
                                const Spacer(),
                                tool(
                                  'Grid',
                                  grid ? Icons.grid_on : Icons.grid_off,
                                  () => setState(() => grid = !grid),
                                ),
                                tool(
                                  'Perception',
                                  sensors
                                      ? Icons.visibility
                                      : Icons.visibility_off,
                                  () => setState(() => sensors = !sensors),
                                ),
                                tool(
                                  'Trajectory',
                                  trail ? Icons.timeline : Icons.remove,
                                  () => setState(() => trail = !trail),
                                ),
                                tool(
                                  'Fit arena',
                                  Icons.fit_screen,
                                  () => camera.value = Matrix4.identity(),
                                ),
                              ],
                            ),
                            gap,
                            Expanded(child: viewport(data)),
                            gap,
                            Row(
                              children: [
                                tag('SEED  ${s["seed"]}'),
                                gap,
                                tag('•  PROVISIONAL GEOMETRY'),
                                const Spacer(),
                                if (!editing &&
                                    data['checks'] != null &&
                                    s['state'] != 'paused') ...[
                                  tag(
                                    data['checks']['result'],
                                    data['checks']['result'] == 'PASS'
                                        ? mint
                                        : orange,
                                  ),
                                  gap,
                                ],
                                Text(
                                  editing ? 'Editing' : data['phase'],
                                  style: const TextStyle(
                                    color: orange,
                                    fontWeight: FontWeight.w600,
                                  ),
                                ),
                              ],
                            ),
                          ],
                        ),
                      ),
                    ),
                    gap,
                    timeline(data),
                  ],
                ),
              ),
              gap,
              SizedBox(width: 288, child: editing ? editor() : telemetry(data)),
            ],
          ),
        ),
      ],
    );
  }

  @override
  Widget build(BuildContext context) {
    final s = latest;
    return Scaffold(
      body: SafeArea(
        child: LayoutBuilder(
          builder: (ctx, c) {
            return SingleChildScrollView(
              scrollDirection: Axis.horizontal,
              child: SingleChildScrollView(
                child: SizedBox(
                  width: math.max(980, c.maxWidth),
                  height: math.max(660, c.maxHeight),
                  child: Padding(
                    padding: const EdgeInsets.all(18),
                    child: Column(
                      children: [
                        Row(
                          children: [
                            const Icon(
                              Icons.brightness_3_rounded,
                              color: orange,
                              size: 30,
                            ),
                            gap,
                            const Text(
                              'LUNABOTICS',
                              style: TextStyle(
                                fontWeight: FontWeight.w800,
                                letterSpacing: 2,
                                fontSize: 19,
                              ),
                            ),
                            gap,
                            tag(' /   ROVER SIMULATOR'),
                            const Spacer(),
                            Icon(
                              Icons.circle,
                              size: 9,
                              color: error != null ? orange : mint,
                            ),
                            gap,
                            tag(
                              error != null
                                  ? 'OFFLINE'
                                  : 'PYTHON  •  ${(s?["state"] ?? "starting").toUpperCase()}',
                              mint,
                            ),
                            tool(
                              'Restart Python engine',
                              Icons.power_settings_new,
                              restart,
                            ),
                            gap,
                            OutlinedButton.icon(
                              onPressed:
                                  s != null &&
                                      s['tick'] > 0 &&
                                      !editing &&
                                      error == null
                                  ? () => host.send('export')
                                  : null,
                              icon: const Icon(Icons.file_download_outlined),
                              label: const Text('Export validation JSON'),
                            ),
                          ],
                        ),
                        const Divider(height: 24),
                        Expanded(
                          child: error != null
                              ? Center(child: SelectableText(error!))
                              : s == null
                              ? const Center(child: CircularProgressIndicator())
                              : body(s),
                        ),
                      ],
                    ),
                  ),
                ),
              ),
            );
          },
        ),
      ),
    );
  }
}
