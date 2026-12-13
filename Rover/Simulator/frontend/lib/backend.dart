import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'package:flutter/foundation.dart' show kReleaseMode;

typedef Json = Map<String, dynamic>;

/// Python owns the clock. Only complete lines are sent to the UI.
class Backend {
  final void Function(Json) receive;
  final void Function(String) failed;
  Backend(this.receive, this.failed);
  Process? _child;
  int _request = 0, _generation = 0;
  String _diagnostic = '';

  Future<void> start() async {
    final generation = ++_generation;
    await _stop();
    if (_generation != generation) return;
    _diagnostic = '';
    final binary = File(Platform.resolvedExecutable).parent;
    final bundled = File('${binary.path}/backend/RoverSimulationEngine.exe');
    final root =
        [
          Directory.current,
          Directory.current.parent,
          Directory('Rover/Simulator'),
        ].firstWhere(
          (d) => File('${d.path}/backend/server.py').existsSync(),
          orElse: () => Directory.current,
        );
    final script =
        Platform.environment['LUNA_BACKEND'] ??
        '${root.path}/backend/server.py';
    final env = Platform.environment['LUNA_PYTHON'];
    final venv = File(
      '${root.path}/.venv/${Platform.isWindows ? "Scripts/python.exe" : "bin/python"}',
    );
    final python =
        env ??
        (venv.existsSync()
            ? venv.path
            : (Platform.isWindows ? 'python' : 'python3'));
    final packaged = bundled.existsSync();
    if (kReleaseMode && !packaged) {
      failed(
        'Missing bundled Python engine. Extract the complete Windows package.',
      );
      return;
    }
    try {
      final child = await Process.start(
        packaged ? bundled.path : python,
        packaged ? [] : ['-u', script],
        environment: {'PYTHONIOENCODING': 'utf-8'},
      );
      if (_generation != generation) {
        child.kill();
        return;
      }
      _child = child;
      void report(Object e) {
        if (generation == _generation) failed(e.toString());
      }

      child.stdin.done.catchError((Object e) {
        report(e);
      });
      child.stderr.transform(const Utf8Decoder(allowMalformed: true)).listen((
        line,
      ) {
        _diagnostic = line.trim();
      });
      child.stdout
          .transform(utf8.decoder)
          .transform(const LineSplitter())
          .listen((line) {
            if (generation != _generation) return;
            try {
              final data = jsonDecode(line) as Json;
              if (data['version'] != 1)
                throw const FormatException('Unexpected protocol version');
              receive(data);
            } catch (e) {
              report(e);
            }
          }, onError: report);
      child.exitCode.then((code) {
        if (generation == _generation) {
          _child = null;
          report('Engine exited ($code) $_diagnostic');
        }
      });
    } catch (e) {
      if (generation == _generation) failed('Cannot start Python. $e');
    }
  }

  int send(String action, [Json fields = const {}]) {
    _child?.stdin.writeln(
      jsonEncode({'cmd': action, 'request': ++_request, ...fields}),
    );
    return _request;
  }

  Future<void> _stop() async {
    final old = _child;
    _child = null;
    if (old == null) return;
    try {
      old.stdin.writeln('{"cmd":"shutdown"}');
      await old.stdin.close();
      await old.exitCode.timeout(const Duration(seconds: 3));
    } catch (_) {
      old.kill();
    }
  }

  Future<void> close() async {
    _generation++;
    await _stop();
  }
}
