import 'package:flutter/material.dart';
import 'package:lucide_icons_flutter/lucide_icons.dart';

/// About Dialog Card untuk Settings Page
class AboutSection extends StatelessWidget {
  final VoidCallback? onClose;

  const AboutSection({super.key, this.onClose});

  @override
  Widget build(BuildContext context) {
    final isLight = Theme.of(context).brightness == Brightness.light;

    // Ink neutral ramp
    final cardBg = isLight ? const Color(0xFFFFFFFF) : const Color(0xFF11141C);
    final surfaceRaised =
        isLight ? const Color(0xFFECEFF4) : const Color(0xFF1A1E28);
    final textPrimary =
        isLight ? const Color(0xFF111827) : const Color(0xFFEEF0F5);
    final textSecondary =
        isLight ? const Color(0xFF4B5565) : const Color(0xFFA3A9B8);
    final textMuted =
        isLight ? const Color(0xFF6B7487) : const Color(0xFF7A8296);
    final hairline = textPrimary.withValues(alpha: 0.08);

    return Container(
      padding: const EdgeInsets.all(20),
      decoration: BoxDecoration(
        color: cardBg,
        borderRadius: BorderRadius.circular(12),
        border: Border.all(color: hairline, width: 1),
        boxShadow: isLight
            ? const [
                BoxShadow(
                  color: Color(0x0F000000),
                  blurRadius: 24,
                  offset: Offset(0, 8),
                ),
              ]
            : null,
      ),
      child: Column(
        mainAxisSize: MainAxisSize.min,
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          // Header
          Row(
            children: [
              Text(
                'About',
                style: TextStyle(
                  fontSize: 16,
                  fontWeight: FontWeight.w500,
                  color: textPrimary,
                ),
              ),
              if (onClose != null) ...[
                const Spacer(),
                Material(
                  color: Colors.transparent,
                  child: InkWell(
                    onTap: onClose,
                    borderRadius: BorderRadius.circular(6),
                    child: Padding(
                      padding: const EdgeInsets.all(4),
                      child: Icon(
                        LucideIcons.x,
                        size: 16,
                        color: textMuted,
                      ),
                    ),
                  ),
                ),
              ],
            ],
          ),
          const SizedBox(height: 16),

          // App Info
          _buildInfoRow(
            'Application',
            'VEPTRON Dashboard',
            textPrimary,
            textSecondary,
          ),
          _buildInfoRow(
            'Version',
            '3.0',
            textPrimary,
            textSecondary,
            isMono: true,
          ),
          _buildInfoRow(
            'Platform',
            'Flutter Linux',
            textPrimary,
            textSecondary,
          ),

          const SizedBox(height: 16),
          Divider(color: hairline, height: 1),
          const SizedBox(height: 16),

          // Hardware Info
          Text(
            'Connected hardware',
            style: TextStyle(
              fontSize: 12,
              fontWeight: FontWeight.w500,
              color: textMuted,
            ),
          ),
          const SizedBox(height: 8),
          _buildHardwareGrid(textPrimary, textMuted, surfaceRaised, hairline),

          const SizedBox(height: 16),
          Divider(color: hairline, height: 1),
          const SizedBox(height: 16),

          // Credits
          Text(
            'Development',
            style: TextStyle(
              fontSize: 12,
              fontWeight: FontWeight.w500,
              color: textMuted,
            ),
          ),
          const SizedBox(height: 8),
          Text(
            'VEPTRON Dashboard — Vehicle Environment Perception and Telemetry for Real-time Observation and Navigation.',
            style: TextStyle(
              fontSize: 13,
              color: textSecondary,
              height: 1.5,
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildHardwareGrid(
    Color textPrimary,
    Color textMuted,
    Color chipBg,
    Color hairline,
  ) {
    final items = [
      ('Jetson Xavier NX', LucideIcons.cpu),
      ('ZED Camera', LucideIcons.camera),
      ('Hokuyo LiDAR', LucideIcons.radar),
      ('Emlid RTK GPS', LucideIcons.navigation),
      ('Witmotion IMU', LucideIcons.gauge),
    ];

    return Wrap(
      spacing: 8,
      runSpacing: 8,
      children: items
          .map(
            (item) => Container(
              height: 32,
              padding: const EdgeInsets.symmetric(horizontal: 10),
              decoration: BoxDecoration(
                color: chipBg,
                borderRadius: BorderRadius.circular(6),
                border: Border.all(color: hairline),
              ),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Icon(item.$2, size: 14, color: textMuted),
                  const SizedBox(width: 8),
                  Text(
                    item.$1,
                    style: TextStyle(
                      fontSize: 12,
                      fontWeight: FontWeight.w400,
                      color: textPrimary,
                    ),
                  ),
                ],
              ),
            ),
          )
          .toList(),
    );
  }

  Widget _buildInfoRow(
    String label,
    String value,
    Color textPrimary,
    Color textSecondary, {
    bool isMono = false,
  }) {
    return Padding(
      padding: const EdgeInsets.only(bottom: 8),
      child: Row(
        mainAxisAlignment: MainAxisAlignment.spaceBetween,
        children: [
          Text(label, style: TextStyle(fontSize: 13, color: textSecondary)),
          Text(
            value,
            style: TextStyle(
              fontSize: 13,
              fontWeight: FontWeight.w500,
              fontFamily: isMono ? 'monospace' : null,
              fontFeatures: isMono ? const [FontFeature.tabularFigures()] : null,
              color: textPrimary,
            ),
          ),
        ],
      ),
    );
  }
}
