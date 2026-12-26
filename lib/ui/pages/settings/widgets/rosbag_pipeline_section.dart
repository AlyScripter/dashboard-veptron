import 'package:file_picker/file_picker.dart';
import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:lucide_icons_flutter/lucide_icons.dart';
import '../../../../services/data_source_service.dart';
import '../../../../services/rosbag_pipeline_service.dart';
import '../../navigation/widgets/in_app_notification_widget.dart';

/// Card automasi & monitoring step-by-step pipeline rosbag (Fase 1-9)
class RosbagPipelineSection extends StatefulWidget {
  const RosbagPipelineSection({super.key});

  @override
  State<RosbagPipelineSection> createState() => _RosbagPipelineSectionState();
}

class _RosbagPipelineSectionState extends State<RosbagPipelineSection> {
  final RosbagPipelineService _pipeline = RosbagPipelineService();
  final DataSourceService _dataSource = DataSourceService();
  final ScrollController _logScrollController = ScrollController();

  List<String> _rawBags = [];
  bool _loadingBags = false;
  bool _fast3 = true;
  bool _forceRerun = false;
  bool _showLogs = false;
  int _lastLogCount = 0;

  @override
  void initState() {
    super.initState();
    _pipeline.addListener(_onPipelineChanged);
    _init();
  }

  Future<void> _init() async {
    await _pipeline.detectEnvironment();
    await _loadRawBags();
  }

  void _onPipelineChanged() {
    if (!mounted) return;
    if (_showLogs && _pipeline.logs.length != _lastLogCount) {
      _lastLogCount = _pipeline.logs.length;
      WidgetsBinding.instance.addPostFrameCallback((_) {
        if (_logScrollController.hasClients) {
          _logScrollController.jumpTo(
            _logScrollController.position.maxScrollExtent,
          );
        }
      });
    }
    setState(() {});
  }

  Future<void> _loadRawBags() async {
    setState(() => _loadingBags = true);
    try {
      final bags = await _pipeline.listRawRosbags();
      if (!mounted) return;
      setState(() {
        _rawBags = bags;
        _loadingBags = false;
      });
      if (_pipeline.selectedBag == null && bags.isNotEmpty) {
        await _pipeline.selectBag(bags.first);
      }
    } catch (_) {
      if (mounted) setState(() => _loadingBags = false);
    }
  }

  @override
  void dispose() {
    _pipeline.removeListener(_onPipelineChanged);
    _logScrollController.dispose();
    super.dispose();
  }

  String _formatDuration(double seconds) {
    final s = seconds.round();
    if (s < 60) return '${seconds.toStringAsFixed(1)}s';
    final m = s ~/ 60;
    final remS = s % 60;
    if (m < 60) return '${m}m ${remS.toString().padLeft(2, '0')}s';
    final h = m ~/ 60;
    final remM = m % 60;
    return '${h}h ${remM.toString().padLeft(2, '0')}m';
  }

  Future<void> _handleUploadBag() async {
    if (_pipeline.isRunning || _pipeline.isUploading) return;
    try {
      final result = await FilePicker.platform.pickFiles(
        type: FileType.custom,
        allowedExtensions: ['bag'],
        dialogTitle: 'Select rosbag file',
      );
      if (result == null || result.files.isEmpty) return;
      final path = result.files.first.path;
      if (path == null) return;

      final copiedName = await _pipeline.uploadRawRosbag(path);
      if (!mounted) return;
      if (copiedName != null) {
        await _loadRawBags();
        await _pipeline.selectBag(copiedName);
        if (!mounted) return;
        CenterNotification.show(
          context,
          title: 'Rosbag added',
          message: 'Copied $copiedName to pipeline/rosbags/',
          kind: NotificationKind.success,
        );
      } else {
        CenterNotification.show(
          context,
          title: 'Upload failed',
          message: _pipeline.lastError,
          kind: NotificationKind.error,
        );
      }
    } catch (e) {
      if (!mounted) return;
      CenterNotification.show(
        context,
        title: 'Upload failed',
        message: '$e',
        kind: NotificationKind.error,
      );
    }
  }

  Future<void> _handleStart({String? fromPhase}) async {
    final bag = _pipeline.selectedBag;
    if (bag == null || bag.isEmpty) {
      CenterNotification.show(
        context,
        title: 'No rosbag selected',
        message: 'Select or upload a .bag file first',
        kind: NotificationKind.warning,
      );
      return;
    }

    final started = await _pipeline.startPipeline(
      bagFilename: bag,
      fast3: _fast3,
      force: _forceRerun && fromPhase == null,
      fromPhase: fromPhase,
    );

    if (!started && mounted && _pipeline.lastError.isNotEmpty) {
      CenterNotification.show(
        context,
        title: 'Failed to start pipeline',
        message: _pipeline.lastError,
        kind: NotificationKind.error,
      );
    }
  }

  Future<void> _handleSelectOutputForPlayback(String outputName) async {
    await _dataSource.setMode(DataSourceMode.rosbag);
    await _dataSource.setRosbagSettings(rosbagFile: outputName);
    if (!mounted) return;
    CenterNotification.show(
      context,
      title: 'Output selected',
      message: '$outputName is ready to play on the left panel',
      kind: NotificationKind.success,
    );
  }

  @override
  Widget build(BuildContext context) {
    final isLight = Theme.of(context).brightness == Brightness.light;

    // Ink neutral ramp
    final cardBg = isLight ? const Color(0xFFFFFFFF) : const Color(0xFF11141C);
    final surfaceRaised =
        isLight ? const Color(0xFFECEFF4) : const Color(0xFF1A1E28);
    final surfaceSubtle =
        isLight ? const Color(0xFFF5F7FA) : const Color(0xFF151924);
    final textPrimary =
        isLight ? const Color(0xFF111827) : const Color(0xFFEEF0F5);
    final textSecondary =
        isLight ? const Color(0xFF4B5565) : const Color(0xFFA3A9B8);
    final textMuted =
        isLight ? const Color(0xFF6B7487) : const Color(0xFF7A8296);
    final hairline = textPrimary.withValues(alpha: 0.08);

    // Single cobalt accent + toned semantics
    final accent = isLight ? const Color(0xFF2563EB) : const Color(0xFF60A5FA);
    final primaryBtnBg =
        isLight ? const Color(0xFF2563EB) : const Color(0xFFEEF0F5);
    final primaryBtnFg =
        isLight ? const Color(0xFFFFFFFF) : const Color(0xFF0B0D14);
    final positive =
        isLight ? const Color(0xFF16A34A) : const Color(0xFF4CC38A);
    final negative =
        isLight ? const Color(0xFFDC2626) : const Color(0xFFE5484D);
    final warning =
        isLight ? const Color(0xFFD97706) : const Color(0xFFF59E0B);

    final runState = _pipeline.runState;
    final isRunning = _pipeline.isRunning;
    final selectedBag = _pipeline.selectedBag;
    final targetOut = _pipeline.targetOutputName;
    final completed = _pipeline.completedPhaseCount;
    final total = _pipeline.phases.length;
    final firstIncomplete = _pipeline.firstIncompletePhaseId;
    final canResume = !_forceRerun && completed > 0 && completed < total;

    return Container(
      padding: const EdgeInsets.all(20),
      decoration: BoxDecoration(
        color: cardBg,
        borderRadius: BorderRadius.circular(12),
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
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          // 1. Header + quiet status indicator
          Row(
            crossAxisAlignment: CrossAxisAlignment.start,
            children: [
              Expanded(
                child: Column(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Text(
                      'Rosbag processing pipeline',
                      style: TextStyle(
                        fontSize: 15,
                        fontWeight: FontWeight.w500,
                        color: textPrimary,
                      ),
                    ),
                    const SizedBox(height: 4),
                    Text(
                      'Phases 1–9 · BEV & road scene',
                      style: TextStyle(fontSize: 12, color: textMuted),
                    ),
                  ],
                ),
              ),
              const SizedBox(width: 12),
              _buildStatusIndicator(
                runState: runState,
                completed: completed,
                total: total,
                failedPhase: _pipeline.failedPhaseId,
                accent: accent,
                positive: positive,
                negative: negative,
                warning: warning,
                textSecondary: textSecondary,
                textMuted: textMuted,
              ),
            ],
          ),
          const SizedBox(height: 16),

          // 2. Runtime Environment Bar
          _buildEnvironmentBar(
            surfaceSubtle: surfaceSubtle,
            surfaceRaised: surfaceRaised,
            hairline: hairline,
            textPrimary: textPrimary,
            textSecondary: textSecondary,
            textMuted: textMuted,
            positive: positive,
            warning: warning,
          ),
          const SizedBox(height: 16),

          // 3. Raw .bag selector
          Row(
            children: [
              Text(
                'Raw rosbag file',
                style: TextStyle(
                  fontSize: 12,
                  fontWeight: FontWeight.w500,
                  color: textSecondary,
                ),
              ),
              const Spacer(),
              InkWell(
                onTap: (isRunning || _pipeline.isUploading)
                    ? null
                    : _handleUploadBag,
                borderRadius: BorderRadius.circular(6),
                child: Padding(
                  padding: const EdgeInsets.symmetric(
                    horizontal: 8,
                    vertical: 4,
                  ),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      Icon(LucideIcons.upload, size: 14, color: accent),
                      const SizedBox(width: 6),
                      Text(
                        'Upload .bag',
                        style: TextStyle(
                          fontSize: 12,
                          fontWeight: FontWeight.w500,
                          color: accent,
                        ),
                      ),
                    ],
                  ),
                ),
              ),
              const SizedBox(width: 4),
              InkWell(
                onTap: isRunning ? null : _loadRawBags,
                borderRadius: BorderRadius.circular(6),
                child: Padding(
                  padding: const EdgeInsets.all(6),
                  child: _loadingBags
                      ? SizedBox(
                          width: 14,
                          height: 14,
                          child: CircularProgressIndicator(
                            strokeWidth: 1.5,
                            color: textMuted,
                          ),
                        )
                      : Icon(
                          LucideIcons.refreshCw,
                          size: 14,
                          color: textMuted,
                        ),
                ),
              ),
            ],
          ),
          const SizedBox(height: 8),
          Container(
            height: 40,
            padding: const EdgeInsets.symmetric(horizontal: 12),
            decoration: BoxDecoration(
              color: surfaceSubtle,
              borderRadius: BorderRadius.circular(8),
              border: Border.all(color: hairline),
            ),
            child: Row(
              children: [
                Icon(LucideIcons.fileArchive, size: 16, color: textMuted),
                const SizedBox(width: 8),
                Expanded(
                  child: _rawBags.isEmpty
                      ? Text(
                          _loadingBags
                              ? 'Scanning pipeline/rosbags'
                              : 'No .bag files in pipeline/rosbags',
                          style: TextStyle(fontSize: 13, color: textMuted),
                          overflow: TextOverflow.ellipsis,
                        )
                      : DropdownButtonHideUnderline(
                          child: DropdownButton<String>(
                            isExpanded: true,
                            value: _rawBags.contains(selectedBag)
                                ? selectedBag
                                : null,
                            hint: Text(
                              'Select .bag file',
                              style: TextStyle(fontSize: 13, color: textMuted),
                            ),
                            style: TextStyle(fontSize: 13, color: textPrimary),
                            dropdownColor: cardBg,
                            items: _rawBags.map((bag) {
                              return DropdownMenuItem(
                                value: bag,
                                child: Text(
                                  bag,
                                  overflow: TextOverflow.ellipsis,
                                  style: TextStyle(
                                    fontSize: 13,
                                    color: textPrimary,
                                  ),
                                ),
                              );
                            }).toList(),
                            onChanged: isRunning
                                ? null
                                : (val) => _pipeline.selectBag(val),
                          ),
                        ),
                ),
              ],
            ),
          ),

          // Upload progress bar
          if (_pipeline.isUploading) ...[
            const SizedBox(height: 8),
            Row(
              children: [
                Expanded(
                  child: ClipRRect(
                    borderRadius: BorderRadius.circular(4),
                    child: LinearProgressIndicator(
                      value: _pipeline.uploadProgress,
                      minHeight: 4,
                      backgroundColor: hairline,
                      color: accent,
                    ),
                  ),
                ),
                const SizedBox(width: 8),
                Text(
                  '${(_pipeline.uploadProgress * 100).round()}%',
                  style: TextStyle(
                    fontSize: 12,
                    fontFamily: 'monospace',
                    fontFeatures: const [FontFeature.tabularFigures()],
                    color: textSecondary,
                  ),
                ),
              ],
            ),
          ],

          // Target output path (quiet mono meta)
          if (targetOut != null) ...[
            const SizedBox(height: 8),
            Text(
              'Output · pipeline/outputs/$targetOut',
              style: TextStyle(
                fontSize: 12,
                color: textMuted,
                fontFamily: 'monospace',
              ),
              overflow: TextOverflow.ellipsis,
            ),
          ],
          const SizedBox(height: 16),

          // 4. Options & Primary Action
          Row(
            children: [
              _buildOptionToggle(
                label: 'Fast phase 3',
                active: _fast3,
                enabled: !isRunning,
                accent: accent,
                surfaceSubtle: surfaceSubtle,
                hairline: hairline,
                textPrimary: textPrimary,
                textMuted: textMuted,
                onTap: () => setState(() => _fast3 = !_fast3),
              ),
              const SizedBox(width: 8),
              _buildOptionToggle(
                label: 'Force re-run',
                active: _forceRerun,
                enabled: !isRunning,
                accent: accent,
                surfaceSubtle: surfaceSubtle,
                hairline: hairline,
                textPrimary: textPrimary,
                textMuted: textMuted,
                onTap: () => setState(() => _forceRerun = !_forceRerun),
              ),
              const Spacer(),
              if (isRunning)
                SizedBox(
                  height: 36,
                  child: ElevatedButton.icon(
                    onPressed: _pipeline.stopPipeline,
                    icon: const Icon(LucideIcons.square, size: 14),
                    label: const Text(
                      'Stop pipeline',
                      style: TextStyle(
                        fontSize: 13,
                        fontWeight: FontWeight.w500,
                      ),
                    ),
                    style: ElevatedButton.styleFrom(
                      backgroundColor: negative,
                      foregroundColor: Colors.white,
                      elevation: 0,
                      padding: const EdgeInsets.symmetric(horizontal: 14),
                      shape: RoundedRectangleBorder(
                        borderRadius: BorderRadius.circular(8),
                      ),
                    ),
                  ),
                )
              else
                SizedBox(
                  height: 36,
                  child: ElevatedButton.icon(
                    onPressed: selectedBag == null
                        ? null
                        : () => _handleStart(
                              fromPhase: canResume ? firstIncomplete : null,
                            ),
                    icon: const Icon(LucideIcons.play, size: 14),
                    label: Text(
                      canResume
                          ? 'Resume phase $firstIncomplete'
                          : 'Run phases 1–9',
                      style: const TextStyle(
                        fontSize: 13,
                        fontWeight: FontWeight.w500,
                      ),
                    ),
                    style: ElevatedButton.styleFrom(
                      backgroundColor: primaryBtnBg,
                      foregroundColor: primaryBtnFg,
                      disabledBackgroundColor: surfaceRaised,
                      disabledForegroundColor: textMuted,
                      elevation: 0,
                      padding: const EdgeInsets.symmetric(horizontal: 16),
                      shape: RoundedRectangleBorder(
                        borderRadius: BorderRadius.circular(8),
                      ),
                    ),
                  ),
                ),
            ],
          ),
          const SizedBox(height: 20),

          // 5. Progress Header & Rail
          Row(
            children: [
              Text(
                '$completed / $total phases complete',
                style: TextStyle(
                  fontSize: 12,
                  fontWeight: FontWeight.w500,
                  fontFeatures: const [FontFeature.tabularFigures()],
                  color: textPrimary,
                ),
              ),
              const Spacer(),
              if (_pipeline.elapsedSeconds > 0)
                Text(
                  _formatDuration(_pipeline.elapsedSeconds),
                  style: TextStyle(
                    fontSize: 12,
                    fontFamily: 'monospace',
                    fontFeatures: const [FontFeature.tabularFigures()],
                    color: textMuted,
                  ),
                ),
            ],
          ),
          const SizedBox(height: 8),
          ClipRRect(
            borderRadius: BorderRadius.circular(4),
            child: LinearProgressIndicator(
              value: _pipeline.overallProgress,
              minHeight: 4,
              backgroundColor: hairline,
              color: runState == PipelineRunState.failed
                  ? negative
                  : runState == PipelineRunState.completed
                      ? positive
                      : accent,
            ),
          ),
          if (isRunning && _pipeline.isJetson) ...[
            const SizedBox(height: 8),
            Text(
              'Jetson low-RAM mode is active (per-phase isolation). Avoid resizing the window during phase 3 or 6.',
              style: TextStyle(fontSize: 12, color: textMuted, height: 1.4),
            ),
          ],
          const SizedBox(height: 16),

          // 6. 11-Phase Diagnostic Stepper (Moment)
          Container(
            decoration: BoxDecoration(
              color: surfaceSubtle,
              borderRadius: BorderRadius.circular(8),
              border: Border.all(color: hairline),
            ),
            child: Column(
              children: List.generate(_pipeline.phases.length, (index) {
                final phase = _pipeline.phases[index];
                final isLast = index == _pipeline.phases.length - 1;
                return _buildPhaseRow(
                  phase: phase,
                  isLast: isLast,
                  hairline: hairline,
                  surfaceRaised: surfaceRaised,
                  textPrimary: textPrimary,
                  textSecondary: textSecondary,
                  textMuted: textMuted,
                  accent: accent,
                  positive: positive,
                  negative: negative,
                  warning: warning,
                );
              }),
            ),
          ),

          // 7. Error Box
          if (runState == PipelineRunState.failed &&
              _pipeline.lastError.isNotEmpty) ...[
            const SizedBox(height: 12),
            _buildErrorBox(
              negative: negative,
              hairline: hairline,
              failedPhaseId: _pipeline.failedPhaseId,
              errorMessage: _pipeline.lastError,
              failedItems: _pipeline.phases
                  .where((p) => p.status == PhaseStatus.failed)
                  .expand((p) => p.failedItems)
                  .toList(),
            ),
          ],

          // 8. Completion Banner
          if (runState == PipelineRunState.completed && targetOut != null) ...[
            const SizedBox(height: 12),
            _buildCompletionBanner(
              positive: positive,
              isLight: isLight,
              outputName: targetOut,
              textSecondary: textSecondary,
            ),
          ],

          // 9. Collapsible Live Process Log
          const SizedBox(height: 12),
          _buildLiveLogSection(
            surfaceSubtle: surfaceSubtle,
            hairline: hairline,
            textSecondary: textSecondary,
            textMuted: textMuted,
            negative: negative,
          ),
        ],
      ),
    );
  }

  Widget _buildStatusIndicator({
    required PipelineRunState runState,
    required int completed,
    required int total,
    required String? failedPhase,
    required Color accent,
    required Color positive,
    required Color negative,
    required Color warning,
    required Color textSecondary,
    required Color textMuted,
  }) {
    String label;
    Color dotColor;

    switch (runState) {
      case PipelineRunState.running:
        label = 'Running · $completed/$total';
        dotColor = accent;
        break;
      case PipelineRunState.completed:
        label = 'Complete';
        dotColor = positive;
        break;
      case PipelineRunState.failed:
        label = failedPhase != null ? 'Failed · Phase $failedPhase' : 'Failed';
        dotColor = negative;
        break;
      case PipelineRunState.cancelled:
        label = 'Cancelled';
        dotColor = warning;
        break;
      case PipelineRunState.idle:
        label = completed > 0 ? 'Partial · $completed/$total' : 'Idle';
        dotColor = completed > 0 ? accent : textMuted;
        break;
    }

    return Padding(
      padding: const EdgeInsets.only(top: 2),
      child: Row(
        mainAxisSize: MainAxisSize.min,
        children: [
          Container(
            width: 6,
            height: 6,
            decoration: BoxDecoration(
              color: dotColor,
              shape: BoxShape.circle,
            ),
          ),
          const SizedBox(width: 8),
          Text(
            label,
            style: TextStyle(
              fontSize: 12,
              fontWeight: FontWeight.w500,
              fontFamily: 'monospace',
              fontFeatures: const [FontFeature.tabularFigures()],
              color: textSecondary,
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildEnvironmentBar({
    required Color surfaceSubtle,
    required Color surfaceRaised,
    required Color hairline,
    required Color textPrimary,
    required Color textSecondary,
    required Color textMuted,
    required Color positive,
    required Color warning,
  }) {
    final effective = _pipeline.effectiveBackend;
    final venvReady = _pipeline.hasLocalVenv;
    final dockerReady = _pipeline.hasDockerImage;
    final isReady = effective == PipelineBackend.dockerGpu
        ? dockerReady
        : venvReady;
    final dotColor = isReady ? positive : warning;

    final envText = effective == PipelineBackend.dockerGpu
        ? (dockerReady
            ? 'Docker GPU ready (${_pipeline.isJetson ? "Jetson" : "x86"})'
            : 'Docker image not built')
        : (venvReady
            ? 'Local venv ready (CUDA)'
            : 'Local venv not set up');

    return Container(
      height: 36,
      padding: const EdgeInsets.symmetric(horizontal: 12),
      decoration: BoxDecoration(
        color: surfaceSubtle,
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: hairline),
      ),
      child: Row(
        children: [
          Container(
            width: 6,
            height: 6,
            decoration: BoxDecoration(
              color: dotColor,
              shape: BoxShape.circle,
            ),
          ),
          const SizedBox(width: 8),
          Expanded(
            child: Text(
              envText,
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w400,
                color: textSecondary,
              ),
              overflow: TextOverflow.ellipsis,
            ),
          ),
          const SizedBox(width: 8),
          DropdownButtonHideUnderline(
            child: DropdownButton<PipelineBackend>(
              isDense: true,
              value: _pipeline.selectedBackend,
              dropdownColor: surfaceRaised,
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w500,
                color: textPrimary,
              ),
              items: const [
                DropdownMenuItem(
                  value: PipelineBackend.auto,
                  child: Text('Auto'),
                ),
                DropdownMenuItem(
                  value: PipelineBackend.localVenv,
                  child: Text('Local Venv'),
                ),
                DropdownMenuItem(
                  value: PipelineBackend.dockerGpu,
                  child: Text('Docker GPU'),
                ),
              ],
              onChanged: _pipeline.isRunning
                  ? null
                  : (val) {
                      if (val != null) _pipeline.setBackend(val);
                    },
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildOptionToggle({
    required String label,
    required bool active,
    required bool enabled,
    required Color accent,
    required Color surfaceSubtle,
    required Color hairline,
    required Color textPrimary,
    required Color textMuted,
    required VoidCallback onTap,
  }) {
    return InkWell(
      onTap: enabled ? onTap : null,
      borderRadius: BorderRadius.circular(6),
      child: Container(
        height: 32,
        padding: const EdgeInsets.symmetric(horizontal: 10),
        decoration: BoxDecoration(
          color: surfaceSubtle,
          borderRadius: BorderRadius.circular(6),
          border: Border.all(
            color: active ? accent.withValues(alpha: 0.5) : hairline,
          ),
        ),
        child: Row(
          mainAxisSize: MainAxisSize.min,
          children: [
            Icon(
              active ? LucideIcons.squareCheck : LucideIcons.square,
              size: 14,
              color: active ? accent : textMuted,
            ),
            const SizedBox(width: 6),
            Text(
              label,
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w400,
                color: active ? textPrimary : textMuted,
              ),
            ),
          ],
        ),
      ),
    );
  }

  Widget _buildPhaseRow({
    required PipelinePhaseInfo phase,
    required bool isLast,
    required Color hairline,
    required Color surfaceRaised,
    required Color textPrimary,
    required Color textSecondary,
    required Color textMuted,
    required Color accent,
    required Color positive,
    required Color negative,
    required Color warning,
  }) {
    Widget statusIcon;
    Color rowBg = Colors.transparent;

    switch (phase.status) {
      case PhaseStatus.pending:
        statusIcon = Icon(
          LucideIcons.circle,
          size: 14,
          color: textMuted.withValues(alpha: 0.45),
        );
        break;
      case PhaseStatus.running:
        rowBg = surfaceRaised;
        statusIcon = SizedBox(
          width: 14,
          height: 14,
          child: CircularProgressIndicator(
            strokeWidth: 1.8,
            color: accent,
          ),
        );
        break;
      case PhaseStatus.done:
      case PhaseStatus.skipped:
        statusIcon = Icon(
          LucideIcons.circleCheck,
          size: 15,
          color: positive,
        );
        break;
      case PhaseStatus.failed:
        rowBg = negative.withValues(alpha: 0.06);
        statusIcon = Icon(
          LucideIcons.circleX,
          size: 15,
          color: negative,
        );
        break;
    }

    String? rightMeta;
    if (phase.status == PhaseStatus.running) {
      rightMeta = _formatDuration(_pipeline.currentPhaseElapsedSeconds);
    } else if (phase.durationSeconds != null) {
      rightMeta = _formatDuration(phase.durationSeconds!);
    }

    return Container(
      constraints: const BoxConstraints(minHeight: 36),
      padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
      decoration: BoxDecoration(
        color: rowBg,
        border: isLast
            ? null
            : Border(bottom: BorderSide(color: hairline, width: 1)),
      ),
      child: Row(
        children: [
          SizedBox(width: 20, child: Center(child: statusIcon)),
          const SizedBox(width: 8),
          SizedBox(
            width: 28,
            child: Text(
              phase.id,
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w500,
                fontFamily: 'monospace',
                fontFeatures: const [FontFeature.tabularFigures()],
                color: phase.status == PhaseStatus.running
                    ? accent
                    : textMuted,
              ),
            ),
          ),
          const SizedBox(width: 8),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              mainAxisSize: MainAxisSize.min,
              children: [
                Text(
                  phase.title,
                  style: TextStyle(
                    fontSize: 13,
                    fontWeight: phase.status == PhaseStatus.running
                        ? FontWeight.w500
                        : FontWeight.w400,
                    color: phase.status == PhaseStatus.pending
                        ? textSecondary
                        : textPrimary,
                  ),
                ),
                if (phase.status == PhaseStatus.running ||
                    phase.status == PhaseStatus.failed) ...[
                  const SizedBox(height: 2),
                  Text(
                    phase.status == PhaseStatus.failed
                        ? (phase.errorMessage ?? 'Phase failed')
                        : phase.subtitle,
                    style: TextStyle(
                      fontSize: 12,
                      color: phase.status == PhaseStatus.failed
                          ? negative
                          : textMuted,
                    ),
                    maxLines: 1,
                    overflow: TextOverflow.ellipsis,
                  ),
                ],
              ],
            ),
          ),
          if (phase.status == PhaseStatus.skipped)
            Padding(
              padding: const EdgeInsets.only(right: 8),
              child: Text(
                'cached',
                style: TextStyle(
                  fontSize: 12,
                  fontFamily: 'monospace',
                  color: textMuted,
                ),
              ),
            ),
          if (phase.nWarn > 0)
            Padding(
              padding: const EdgeInsets.only(right: 8),
              child: Text(
                '${phase.nWarn} warn',
                style: TextStyle(
                  fontSize: 12,
                  fontFamily: 'monospace',
                  fontFeatures: const [FontFeature.tabularFigures()],
                  color: warning,
                ),
              ),
            ),
          if (rightMeta != null)
            Text(
              rightMeta,
              style: TextStyle(
                fontSize: 12,
                fontFamily: 'monospace',
                fontFeatures: const [FontFeature.tabularFigures()],
                color: textMuted,
              ),
            ),
        ],
      ),
    );
  }

  Widget _buildErrorBox({
    required Color negative,
    required Color hairline,
    required String? failedPhaseId,
    required String errorMessage,
    required List<String> failedItems,
  }) {
    return Container(
      padding: const EdgeInsets.all(12),
      decoration: BoxDecoration(
        color: negative.withValues(alpha: 0.06),
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: negative.withValues(alpha: 0.3)),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Row(
            children: [
              Icon(LucideIcons.triangleAlert, size: 16, color: negative),
              const SizedBox(width: 8),
              Expanded(
                child: Text(
                  failedPhaseId != null
                      ? 'Stopped at phase $failedPhaseId'
                      : 'Processing failed',
                  style: TextStyle(
                    fontSize: 13,
                    fontWeight: FontWeight.w500,
                    color: negative,
                  ),
                ),
              ),
              if (failedPhaseId != null)
                TextButton.icon(
                  onPressed: () => _handleStart(fromPhase: failedPhaseId),
                  icon: Icon(LucideIcons.rotateCcw, size: 14, color: negative),
                  label: Text(
                    'Retry phase $failedPhaseId',
                    style: TextStyle(
                      fontSize: 12,
                      fontWeight: FontWeight.w500,
                      color: negative,
                    ),
                  ),
                  style: TextButton.styleFrom(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 8,
                      vertical: 4,
                    ),
                    minimumSize: Size.zero,
                    tapTargetSize: MaterialTapTargetSize.shrinkWrap,
                  ),
                ),
            ],
          ),
          const SizedBox(height: 8),
          Text(
            errorMessage,
            style: TextStyle(fontSize: 12, color: negative, height: 1.4),
          ),
          if (failedItems.isNotEmpty) ...[
            const SizedBox(height: 6),
            ...failedItems.take(4).map(
                  (item) => Text(
                    '· $item',
                    style: TextStyle(
                      fontSize: 12,
                      color: negative.withValues(alpha: 0.9),
                      height: 1.4,
                    ),
                  ),
                ),
          ],
        ],
      ),
    );
  }

  Widget _buildCompletionBanner({
    required Color positive,
    required bool isLight,
    required String outputName,
    required Color textSecondary,
  }) {
    return Container(
      padding: const EdgeInsets.all(12),
      decoration: BoxDecoration(
        color: positive.withValues(alpha: 0.06),
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: positive.withValues(alpha: 0.3)),
      ),
      child: Row(
        children: [
          Icon(LucideIcons.circleCheck, size: 16, color: positive),
          const SizedBox(width: 8),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Text(
                  'Processing complete',
                  style: TextStyle(
                    fontSize: 13,
                    fontWeight: FontWeight.w500,
                    color: positive,
                  ),
                ),
                const SizedBox(height: 2),
                Text(
                  'Output $outputName is ready to play on the left panel',
                  style: TextStyle(fontSize: 12, color: textSecondary),
                ),
              ],
            ),
          ),
          const SizedBox(width: 12),
          SizedBox(
            height: 32,
            child: ElevatedButton(
              onPressed: () => _handleSelectOutputForPlayback(outputName),
              style: ElevatedButton.styleFrom(
                backgroundColor: positive,
                foregroundColor:
                    isLight ? Colors.white : const Color(0xFF0B0D14),
                elevation: 0,
                padding: const EdgeInsets.symmetric(horizontal: 12),
                shape: RoundedRectangleBorder(
                  borderRadius: BorderRadius.circular(6),
                ),
              ),
              child: const Text(
                'Select output',
                style: TextStyle(fontSize: 12, fontWeight: FontWeight.w500),
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildLiveLogSection({
    required Color surfaceSubtle,
    required Color hairline,
    required Color textSecondary,
    required Color textMuted,
    required Color negative,
  }) {
    final logs = _pipeline.logs;
    return Container(
      decoration: BoxDecoration(
        color: surfaceSubtle,
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: hairline),
      ),
      child: Column(
        children: [
          InkWell(
            onTap: () => setState(() => _showLogs = !_showLogs),
            borderRadius: BorderRadius.circular(8),
            child: Container(
              height: 36,
              padding: const EdgeInsets.symmetric(horizontal: 12),
              child: Row(
                children: [
                  Icon(LucideIcons.terminal, size: 14, color: textMuted),
                  const SizedBox(width: 8),
                  Text(
                    'Process log',
                    style: TextStyle(
                      fontSize: 12,
                      fontWeight: FontWeight.w500,
                      color: textSecondary,
                    ),
                  ),
                  const SizedBox(width: 8),
                  Text(
                    '${logs.length}',
                    style: TextStyle(
                      fontSize: 12,
                      fontFamily: 'monospace',
                      fontFeatures: const [FontFeature.tabularFigures()],
                      color: textMuted,
                    ),
                  ),
                  const Spacer(),
                  if (logs.isNotEmpty) ...[
                    InkWell(
                      onTap: () {
                        Clipboard.setData(ClipboardData(text: logs.join('\n')));
                        CenterNotification.show(
                          context,
                          title: 'Logs copied',
                          message: 'Pipeline logs copied to clipboard',
                          kind: NotificationKind.info,
                        );
                      },
                      borderRadius: BorderRadius.circular(4),
                      child: Padding(
                        padding: const EdgeInsets.all(6),
                        child: Icon(
                          LucideIcons.copy,
                          size: 14,
                          color: textMuted,
                        ),
                      ),
                    ),
                    InkWell(
                      onTap: _pipeline.clearLogs,
                      borderRadius: BorderRadius.circular(4),
                      child: Padding(
                        padding: const EdgeInsets.all(6),
                        child: Icon(
                          LucideIcons.trash2,
                          size: 14,
                          color: textMuted,
                        ),
                      ),
                    ),
                  ],
                  Icon(
                    _showLogs
                        ? LucideIcons.chevronUp
                        : LucideIcons.chevronDown,
                    size: 16,
                    color: textMuted,
                  ),
                ],
              ),
            ),
          ),
          if (_showLogs)
            Container(
              height: 160,
              width: double.infinity,
              padding: const EdgeInsets.all(12),
              decoration: BoxDecoration(
                color: const Color(0xFF0B0D14),
                borderRadius: const BorderRadius.only(
                  bottomLeft: Radius.circular(8),
                  bottomRight: Radius.circular(8),
                ),
                border: Border(top: BorderSide(color: hairline)),
              ),
              child: logs.isEmpty
                  ? Text(
                      'No log output yet',
                      style: TextStyle(
                        fontSize: 12,
                        fontFamily: 'monospace',
                        color: textMuted,
                      ),
                    )
                  : ListView.builder(
                      controller: _logScrollController,
                      itemCount: logs.length,
                      itemBuilder: (context, idx) {
                        final line = logs[idx];
                        final isErr = line.contains('[STDERR]') ||
                            line.contains('[ERROR]') ||
                            line.contains('GAGAL');
                        return Text(
                          line,
                          style: TextStyle(
                            fontSize: 12,
                            height: 1.4,
                            fontFamily: 'monospace',
                            color: isErr
                                ? negative
                                : const Color(0xFFA3A9B8),
                          ),
                        );
                      },
                    ),
            ),
        ],
      ),
    );
  }
}
