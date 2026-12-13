import 'dart:math' as math;
import 'package:flutter/material.dart';
import 'backend.dart';

const orange = Color(0xffff9758),
    mint = Color(0xff58e1be),
    blue = Color(0xff72c5ff);
const muted = Color(0xff9babb9),
    edge = Color(0xff2b3744),
    panel = Color(0xff151d26);
double d(num n) => n.toDouble();
Offset spot(Json o) => Offset(d(o['x']), 5 - d(o['z']));

class Arena extends CustomPainter {
  final Json data;
  final List<Json> items;
  final int selected;
  final bool grid, sensors, trail;
  Arena(
    this.data,
    this.items,
    this.selected,
    this.grid,
    this.sensors,
    this.trail,
  );
  @override
  bool shouldRepaint(Arena old) => true;

  @override
  void paint(Canvas canvas, Size size) {
    final scale = size.width / 6.88;
    canvas.scale(scale);
    final bounds = const Rect.fromLTWH(0, 0, 6.88, 5);
    final g = data['geometry'];
    Paint fill(Color color) => Paint()..color = color;
    Paint line(Color color, [double width = .012]) => fill(color)
      ..style = PaintingStyle.stroke
      ..strokeWidth = width;
    Rect box(List coords) => Rect.fromLTRB(
      d(coords[0]),
      5 - d(coords[3]),
      d(coords[2]),
      5 - d(coords[1]),
    );
    void label(
      String text,
      double x,
      double y,
      Color color, [
      double height = .107,
    ]) {
      final p = TextPainter(
        text: TextSpan(
          text: text,
          style: TextStyle(
            color: color,
            fontFamily: 'Roboto',
            fontSize: height * 100,
            fontWeight: FontWeight.w700,
            letterSpacing: 1.1,
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      canvas.save();
      canvas.translate(x, y);
      canvas.scale(.01);
      p.paint(canvas, Offset(-p.width / 2, -p.height / 2));
      canvas.restore();
    }

    void hatch(Rect rect, Color color) {
      canvas.save();
      canvas.clipRect(rect);
      for (double x = rect.left - rect.height; x < rect.right; x += .095) {
        canvas.drawLine(
          Offset(x, rect.bottom),
          Offset(x + rect.height, rect.top),
          line(color, .015),
        );
      }
      canvas.restore();
    }

    canvas.clipRect(bounds);
    canvas.drawRect(bounds, fill(const Color(0xff242b34)));
    final dig = Rect.fromLTWH(0, 0, d(g['excavation_end']), 5);
    final start = box(g['start']),
        build = box(g['construction']),
        berm = box(g['berm']);
    for (final zone in [(dig, blue), (start, mint), (build, orange)]) {
      canvas.drawRect(zone.$1, fill(zone.$2.withAlpha(14)));
      canvas.drawRect(zone.$1, line(zone.$2.withAlpha(130)));
    }
    if (grid) {
      for (int i = 0; i < 28; i++) {
        final stroke = line(Colors.white.withAlpha(i % 4 == 0 ? 31 : 13), .008);
        canvas.drawLine(Offset(i / 4, 0), Offset(i / 4, 5), stroke);
        canvas.drawLine(Offset(0, i / 4), Offset(6.88, i / 4), stroke);
      }
    }
    final duct = d(g['duct']);
    canvas.drawRect(
      bounds.deflate(duct / 2),
      line(const Color(0xff111922), duct),
    );
    canvas.drawRect(bounds.deflate(duct), line(const Color(0xff66737c)));
    canvas.drawRect(bounds.deflate(.01), line(const Color(0xff53616d), .02));
    for (int i = 1; i < 7; i++) {
      label('$i', i.toDouble(), 4.91, muted, .09);
    }
    for (int i = 1; i < 5; i++) {
      label('$i', .085, 5 - i.toDouble(), muted, .09);
    }
    label('EXCAVATION', 1.25, .38, blue);
    label('OBSTACLE FIELD', 4.65, .38, muted);
    label('START', 1.06, 3.20, mint);
    label('CONSTRUCTION', 5.38, 3.575, orange, .092);
    canvas.drawRect(berm, fill(orange.withAlpha(24)));
    hatch(berm, orange.withAlpha(55));
    canvas.drawRect(berm, line(orange, .018));
    label('BERM', 5.38, 4.10, orange);
    for (final tile in data['soil'] ?? []) {
      final height = d(tile[2]);
      final shade = height > 0 ? orange : const Color(0xff080f17);
      canvas.drawRect(
        Rect.fromLTWH(d(tile[0]) * .01, 5 - d(tile[1]) * .01 - .42, .42, .42),
        fill(shade.withAlpha((height.abs() * 1500).clamp(15, 200).round())),
      );
    }
    final column = box(g['column']);
    canvas.drawRect(column, fill(const Color(0xff19212a)));
    hatch(column, muted.withAlpha(100));
    canvas.drawRect(column, line(muted, .02));
    label('COLUMN', column.center.dx, column.bottom + .13, muted, .084);
    canvas.drawRect(
      Rect.fromCenter(
        center: Offset(d(g['marker'][0]) + .08, 5 - d(g['marker'][1])),
        width: .1,
        height: .16,
      ),
      fill(mint),
    );
    for (final (i, o) in items.indexed) {
      final p = spot(o);
      final r = d(o['r']);
      final rock = o['kind'] == 'rock';
      final shape = Rect.fromCircle(center: p, radius: r);
      canvas.drawOval(
        shape,
        Paint()
          ..shader = RadialGradient(
            center: const Alignment(-.4, -.52),
            radius: .85,
            colors: rock
                ? const [
                    Color(0xffebe5d8),
                    Color(0xff988d80),
                    Color(0xff544f4b),
                  ]
                : const [
                    Color(0xff0c1117),
                    Color(0xff171d25),
                    Color(0xff605950),
                  ],
          ).createShader(shape),
      );
      if (rock) {
        final path = Path();
        for (int j = 0; j < 7; j++) {
          final angle = j * 2 * math.pi / 7;
          final q =
              p +
              Offset(math.cos(angle), math.sin(angle)) *
                  r *
                  (j.isEven ? .83 : .64);
          if (j == 0) {
            path.moveTo(q.dx, q.dy);
          } else {
            path.lineTo(q.dx, q.dy);
          }
        }
        canvas.drawPath(path..close(), line(Colors.white24, .018));
      } else {
        canvas.drawOval(shape, line(const Color(0xffc4a98d), .018));
        canvas.drawArc(
          shape.deflate(.045),
          .1,
          2.7,
          false,
          line(const Color(0xffaa9178), .022),
        );
      }
      if (selected == i) canvas.drawCircle(p, r + .04, line(mint, .025));
    }
    if (trail) {
      final path = Path();
      for (final (i, pt) in (data['path'] as List).indexed) {
        if (i == 0) {
          path.moveTo(d(pt[0]), 5 - d(pt[1]));
        } else {
          path.lineTo(d(pt[0]), 5 - d(pt[1]));
        }
      }
      canvas.drawPath(path, line(mint, .022));
    }
    final p = spot(data['pose']);
    final estimate = data['controller']?['estimate'];
    if (estimate != null) {
      final q = spot(estimate);
      canvas.drawLine(p, q, line(blue.withAlpha(175), .016));
      canvas.drawCircle(q, .125, line(blue, .025));
      final theta = d(estimate['yaw']);
      canvas.drawLine(
        q,
        q + Offset(math.sin(theta), -math.cos(theta)) * .22,
        line(blue, .022),
      );
    }
    if (data['scenario'] == 'UMRS mission') {
      const goal = Offset(6.80, 5 - 2.57);
      canvas.drawCircle(goal, .06, fill(blue));
      label('UMRS GOAL', 6.22, 2.43, blue, .095);
    }
    canvas.translate(p.dx, p.dy);
    canvas.rotate(d(data['pose']['yaw']));
    if (sensors) {
      final wedge = Path()
        ..moveTo(0, 0)
        ..arcTo(
          Rect.fromCircle(center: Offset.zero, radius: 3),
          -math.pi / 2 - math.pi * 2 / 9,
          math.pi * 4 / 9,
          false,
        )
        ..close();
      canvas.drawPath(wedge, fill(blue.withAlpha(20)));
      canvas.drawPath(wedge, line(blue.withAlpha(85)));
      for (final obs in data['sensors']['perception']?['obstacles'] ?? []) {
        canvas.drawCircle(
          Offset(d(obs['rel_x']), -d(obs['rel_z'])),
          .035,
          fill(blue),
        );
      }
    }
    final body = RRect.fromRectAndRadius(
      const Rect.fromLTWH(-.43, -.343, .86, .686),
      const Radius.circular(.055),
    );
    canvas.drawRRect(body, fill(const Color(0xff222831)));
    canvas.drawRRect(body, line(orange, .026));
    for (final i in [-1, 1]) {
      for (final j in [-1, 1]) {
        final wheel = Rect.fromCenter(
          center: Offset(i * .5, j * .185),
          width: .12,
          height: .2667,
        );
        canvas.drawRect(wheel, fill(const Color(0xff0e1218)));
        canvas.drawRect(wheel, line(const Color(0xffbcc4cc)));
        for (double y = wheel.top + .04; y < wheel.bottom; y += .05) {
          canvas.drawLine(
            Offset(wheel.left, y),
            Offset(wheel.right, y),
            line(muted),
          );
        }
      }
    }
    canvas.drawRect(const Rect.fromLTWH(-.31, -.38, .62, .085), fill(orange));
    canvas.drawRect(const Rect.fromLTWH(-.28, .165, .56, .10), fill(edge));
    canvas.drawRect(
      Rect.fromLTWH(-.28, .165, .56 * d(data['material']['load_l']) / 20, .1),
      fill(mint),
    );
    canvas.drawPath(
      Path()
        ..moveTo(0, -.225)
        ..lineTo(.15, .09)
        ..lineTo(0, .025)
        ..lineTo(-.15, .09)
        ..close(),
      fill(orange),
    );
  }
}
