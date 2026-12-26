import 'package:flutter/material.dart';
import 'package:lucide_icons_flutter/lucide_icons.dart';
import 'widgets/data_source_section.dart';
import 'widgets/about_section.dart';
import 'widgets/rosbag_pipeline_section.dart';

/// Settings Page — konfigurasi sumber data & pipeline pemrosesan rosbag
class SettingsPage extends StatefulWidget {
  final VoidCallback? onBack;

  const SettingsPage({super.key, this.onBack});

  @override
  State<SettingsPage> createState() => _SettingsPageState();
}

class _SettingsPageState extends State<SettingsPage> {
  void _showAboutDialog(BuildContext context) {
    showDialog<void>(
      context: context,
      barrierDismissible: true,
      builder: (dialogContext) {
        return Dialog(
          backgroundColor: Colors.transparent,
          elevation: 0,
          insetPadding: const EdgeInsets.all(24),
          child: ConstrainedBox(
            constraints: const BoxConstraints(maxWidth: 460),
            child: AboutSection(
              onClose: () => Navigator.of(dialogContext).pop(),
            ),
          ),
        );
      },
    );
  }

  @override
  Widget build(BuildContext context) {
    final isLight = Theme.of(context).brightness == Brightness.light;

    // Ink neutral ramp
    final pageBg = isLight ? const Color(0xFFF5F7FA) : const Color(0xFF0B0D14);
    final cardBg = isLight ? const Color(0xFFFFFFFF) : const Color(0xFF11141C);
    final textPrimary =
        isLight ? const Color(0xFF111827) : const Color(0xFFEEF0F5);
    final textSecondary =
        isLight ? const Color(0xFF4B5565) : const Color(0xFFA3A9B8);
    final hairline = textPrimary.withValues(alpha: 0.08);

    return Scaffold(
      backgroundColor: Colors.transparent,
      body: Container(
        color: pageBg,
        padding: const EdgeInsets.fromLTRB(24, 20, 24, 20),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.stretch,
          children: [
            // Top Bar — tenang di atas kanvas, tanpa floating box berlebihan
            Padding(
              padding: const EdgeInsets.only(bottom: 16),
              child: Row(
                crossAxisAlignment: CrossAxisAlignment.center,
                children: [
                  Column(
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      Text(
                        'Settings',
                        style: TextStyle(
                          fontSize: 20,
                          height: 1.2,
                          fontWeight: FontWeight.w500,
                          color: textPrimary,
                        ),
                      ),
                      const SizedBox(height: 4),
                      Text(
                        'Vehicle data source and rosbag processing',
                        style: TextStyle(
                          fontSize: 13,
                          height: 1.3,
                          fontWeight: FontWeight.w400,
                          color: textSecondary,
                        ),
                      ),
                    ],
                  ),
                  const Spacer(),
                  Tooltip(
                    message: 'About VEPTRON Dashboard',
                    child: Material(
                      color: Colors.transparent,
                      child: InkWell(
                        onTap: () => _showAboutDialog(context),
                        borderRadius: BorderRadius.circular(8),
                        child: Container(
                          height: 36,
                          padding: const EdgeInsets.symmetric(horizontal: 12),
                          decoration: BoxDecoration(
                            color: cardBg,
                            borderRadius: BorderRadius.circular(8),
                            border: Border.all(color: hairline, width: 1),
                            boxShadow: isLight
                                ? const [
                                    BoxShadow(
                                      color: Color(0x0D000000),
                                      blurRadius: 2,
                                      offset: Offset(0, 1),
                                    ),
                                  ]
                                : null,
                          ),
                          child: Row(
                            mainAxisSize: MainAxisSize.min,
                            children: [
                              Icon(
                                LucideIcons.info,
                                size: 16,
                                color: textSecondary,
                              ),
                              const SizedBox(width: 8),
                              Text(
                                'About',
                                style: TextStyle(
                                  fontSize: 13,
                                  fontWeight: FontWeight.w500,
                                  color: textPrimary,
                                ),
                              ),
                            ],
                          ),
                        ),
                      ),
                    ),
                  ),
                ],
              ),
            ),

            // Main Content — proporsi asimetris (5:6) agar daftar 11 fase lega
            Expanded(
              child: Row(
                crossAxisAlignment: CrossAxisAlignment.stretch,
                children: const [
                  Expanded(
                    flex: 5,
                    child: DataSourceSection(),
                  ),
                  SizedBox(width: 16),
                  Expanded(
                    flex: 6,
                    child: SingleChildScrollView(
                      physics: ClampingScrollPhysics(),
                      child: RosbagPipelineSection(),
                    ),
                  ),
                ],
              ),
            ),
          ],
        ),
      ),
    );
  }
}
