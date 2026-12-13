import 'dart:io';
import 'dart:ui' as ui;
import 'package:flutter/services.dart';
import 'package:flutter/rendering.dart';
import 'dart:async';
import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:lunar_sim/main.dart';
import 'package:lunar_sim/arena.dart';
import 'package:lunar_sim/backend.dart';

void main() {
  test('real Python process acknowledges control and restarts', () async {
    final queue = StreamController<Json>();
    final session = Backend(queue.add, queue.addError);
    addTearDown(() async {
      await session.close();
      await queue.close();
    });
    final events = StreamIterator(
      queue.stream.timeout(const Duration(seconds: 10)),
    );
    Future<Json> until(String kind) async {
      while (await events.moveNext()) {
        if (events.current['type'] == 'error') fail(events.current['error']);
        if (events.current['type'] == kind) return events.current;
      }
      throw StateError('Unexpected EOF');
    }

    await session.start();
    final id = (await until('ready'))['run'];
    session.send('start');
    await until('snapshot');
    session.send('pause');
    final paused = await until('ack');
    expect(paused['state'], 'paused');
    session.send('step');
    expect((await until('ack'))['tick'], paused['tick'] + 1);
    session.send('start');
    await until('snapshot');
    session.send('stop');
    expect((await until('ack'))['state'], 'stopped');
    await session.start();
    expect((await until('ready'))['run'], isNot(id));
    await events.cancel();
  });

  testWidgets('Desktop validation and arena editor', (tester) async {
    tester.view.devicePixelRatio = 1;
    tester.view.physicalSize = const Size(1440, 900);
    addTearDown(tester.view.reset);
    Future<void> waitFor(String text) async {
      for (int i = 0; i < 80; i++) {
        await tester.runAsync(
          () => Future<void>.delayed(const Duration(milliseconds: 40)),
        );
        await tester.pump(const Duration(milliseconds: 40));
        if (find.text(text).evaluate().isNotEmpty) return;
      }
      fail('Missing $text');
    }

    final output = Platform.environment['LUNA_CAPTURE'];
    if (output != null) {
      await tester.runAsync(() async {
        final regular = FontLoader('Roboto')
          ..addFont(
            File(
              Platform.environment['LUNA_FONT']!,
            ).readAsBytes().then((v) => ByteData.sublistView(v)),
          );
        await regular.load();
        final icons = FontLoader('MaterialIcons')
          ..addFont(rootBundle.load('fonts/MaterialIcons-Regular.otf'));
        await icons.load();
      });
    }
    await tester.pumpWidget(const RepaintBoundary(child: LunarApp()));
    await waitFor('Start');

    Future<void> capture(String path) async {
      final boundary = tester.renderObject<RenderRepaintBoundary>(
        find.byType(RepaintBoundary).first,
      );
      await tester.runAsync(() async {
        final img = await boundary.toImage();
        final bytes = await img.toByteData(format: ui.ImageByteFormat.png);
        await File(path).writeAsBytes(bytes!.buffer.asUint8List());
        img.dispose();
      });
    }

    if (output != null) await capture(output);
    await tester.tap(find.byTooltip('Single tick'));
    await waitFor('Resume');
    await tester.tap(find.text('Edit arena'));
    await tester.pump();
    expect(find.text('Apply & reset'), findsOneWidget);
    final map = find.byWidgetPredicate(
      (w) => w is CustomPaint && w.painter is Arena,
    );
    final rect = tester.getRect(map);
    final origin =
        rect.topLeft + const Offset(2.96, 2.96) * (rect.width / 6.88);
    await tester.dragFrom(origin, Offset(-rect.width * .30 / 6.88, 0));
    await tester.pump();
    expect(find.text('Remove object'), findsOneWidget);
    expect(find.text('2.66 / 2.04 m'), findsOneWidget);
    await tester.ensureVisible(find.text('Apply & reset'));
    await tester.tap(find.text('Apply & reset'));
    await waitFor('Start');
    final painter = tester.widget<CustomPaint>(map).painter as Arena;
    expect(painter.items.first['x'], closeTo(2.66, 0.001));
    await tester.tap(find.text('Full cycle'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('Manual').last);
    await tester.pumpAndSettle();
    await waitFor(
      'W A S D   Drive      Q   Excavate      E   Deposit      Space   Stop',
    );
    await tester.tap(find.text('Start'));
    await waitFor('PYTHON  •  RUNNING');
    await tester.sendKeyDownEvent(LogicalKeyboardKey.keyW);
    await waitFor('0.035 m/s');
    await tester.sendKeyUpEvent(LogicalKeyboardKey.keyW);
    await waitFor('0.000 m/s');
    await tester.sendKeyDownEvent(LogicalKeyboardKey.keyQ);
    await waitFor('-1120');
    await tester.sendKeyUpEvent(LogicalKeyboardKey.keyQ);
    await tester.sendKeyEvent(LogicalKeyboardKey.space);
    await waitFor('PYTHON  •  STOPPED');
    await tester.tap(find.text('Manual').first);
    await tester.pumpAndSettle();
    await tester.tap(find.text('UMRS mission').last);
    await tester.pumpAndSettle();
    await waitFor('UMRS  /  CLOSED LOOP');
    await tester.tap(find.text('1×'));
    await tester.pumpAndSettle();
    await tester.tap(find.text('10×').last);
    await tester.pumpAndSettle();
    await waitFor('10×');
    await tester.tap(find.text('Start'));
    await waitFor('AutoTurn');
    await tester.tap(find.byTooltip('Pause'));
    await waitFor('PYTHON  •  PAUSED');
    expect(find.text('Position error'), findsOneWidget);
    final live = tester.widget<CustomPaint>(map).painter as Arena;
    expect(live.data['controller']['estimate']['x'], greaterThan(.5));
    if (output != null) await capture('$output.umrs.png');
    await tester.tap(find.byTooltip('Stop'));
    await waitFor('PYTHON  •  STOPPED');
    await tester.pumpWidget(const SizedBox());
    await tester.pump(const Duration(seconds: 4));
  });
}
