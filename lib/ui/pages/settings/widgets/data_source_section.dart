import 'package:flutter/material.dart';
import 'package:lucide_icons_flutter/lucide_icons.dart';
import '../../../../services/data_source_service.dart';
import '../../../../services/ros_service.dart';
import '../../../../services/rosbag_pipeline_service.dart';
import '../../../../services/rosbag_player_service.dart';
import '../../navigation/widgets/in_app_notification_widget.dart';

/// Data Source Section untuk halaman Settings (Live Vehicle & Output Rosbag Playback)
class DataSourceSection extends StatefulWidget {
  const DataSourceSection({super.key});

  @override
  State<DataSourceSection> createState() => _DataSourceSectionState();
}

class _DataSourceSectionState extends State<DataSourceSection> {
  final DataSourceService _dataSourceService = DataSourceService();
  final RosService _rosService = RosService();
  final RosbagPlayerService _rosbagPlayerService = RosbagPlayerService();
  final RosbagPipelineService _pipelineService = RosbagPipelineService();
  int _lastPipelineCompletionCount = 0;

  // Text controllers
  final _liveIpController = TextEditingController();
  final _liveCameraIpController = TextEditingController();
  final _rosbagRosUrlController = TextEditingController();

  // Processed rosbag output folders
  List<String> _availableOutputs = [];
  String? _selectedRosbag;
  bool _loadingRosbags = false;

  // Playback options
  bool _loopPlayback = false;
  double _playbackRate = 1.0;

  // Connection status
  bool _isConnected = false;

  // Theme tokens (Ink neutral ramp + single cobalt accent)
  bool _isLight = false;

  Color get _cardBg =>
      _isLight ? const Color(0xFFFFFFFF) : const Color(0xFF11141C);
  Color get _surfaceSubtle =>
      _isLight ? const Color(0xFFF5F7FA) : const Color(0xFF151924);
  Color get _surfaceRaised =>
      _isLight ? const Color(0xFFECEFF4) : const Color(0xFF1A1E28);
  Color get _textPrimary =>
      _isLight ? const Color(0xFF111827) : const Color(0xFFEEF0F5);
  Color get _textSecondary =>
      _isLight ? const Color(0xFF4B5565) : const Color(0xFFA3A9B8);
  Color get _textMuted =>
      _isLight ? const Color(0xFF6B7487) : const Color(0xFF7A8296);
  Color get _hairline => _textPrimary.withValues(alpha: 0.08);
  Color get _accent =>
      _isLight ? const Color(0xFF2563EB) : const Color(0xFF60A5FA);
  Color get _primaryBtnBg =>
      _isLight ? const Color(0xFF2563EB) : const Color(0xFFEEF0F5);
  Color get _primaryBtnFg =>
      _isLight ? const Color(0xFFFFFFFF) : const Color(0xFF0B0D14);
  Color get _positive =>
      _isLight ? const Color(0xFF16A34A) : const Color(0xFF4CC38A);
  Color get _negative =>
      _isLight ? const Color(0xFFDC2626) : const Color(0xFFE5484D);
  Color get _warning =>
      _isLight ? const Color(0xFFD97706) : const Color(0xFFF59E0B);

  @override
  void initState() {
    super.initState();
    _lastPipelineCompletionCount = _pipelineService.completionCounter;
    _pipelineService.addListener(_onPipelineUpdated);
    _dataSourceService.addListener(_onDataSourceUpdated);
    _initializeService();
    _listenToConnectionStatus();
  }

  void _onPipelineUpdated() {
    if (!mounted) return;
    if (_pipelineService.completionCounter != _lastPipelineCompletionCount) {
      _lastPipelineCompletionCount = _pipelineService.completionCounter;
      final completedOut = _pipelineService.lastCompletedOutputName;
      _loadAvailableOutputs().then((_) {
        if (!mounted || completedOut == null) return;
        if (_availableOutputs.contains(completedOut)) {
          setState(() => _selectedRosbag = completedOut);
          _dataSourceService.setRosbagSettings(rosbagFile: completedOut);
        }
      });
    } else {
      setState(() {});
    }
  }

  void _onDataSourceUpdated() {
    if (!mounted) return;
    final current = _dataSourceService.rosbagFile;
    if (current.isNotEmpty && current != _selectedRosbag) {
      if (_availableOutputs.contains(current)) {
        setState(() => _selectedRosbag = current);
      } else {
        _loadAvailableOutputs();
      }
    }
  }

  Future<void> _initializeService() async {
    await _dataSourceService.initialize();
    _loadSettings();
    await _loadAvailableOutputs();
    _isConnected = _rosService.isConnected;
    await _checkRosbagStatus();
  }

  Future<void> _checkRosbagStatus() async {
    final isPlaying = await _rosbagPlayerService.isRosbagPlaying();
    if (isPlaying && !_rosbagPlayerService.isPlaying && mounted) {
      _showNotification(
        'Rosbag is already running from a previous session',
        title: 'Playback active',
        kind: NotificationKind.info,
      );
    }
  }

  void _listenToConnectionStatus() {
    _rosService.connectionStream.listen((connected) {
      if (mounted) {
        setState(() => _isConnected = connected);
        _dataSourceService.setConnectionStatus(connected);
      }
    });
  }

  void _loadSettings() {
    setState(() {
      final rosUrl = _dataSourceService.liveRosUrl;
      if (rosUrl.isNotEmpty) {
        _liveIpController.text = _extractIpFromUrl(rosUrl);
      }

      final cameraIp = _dataSourceService.liveCameraIp;
      if (cameraIp.isNotEmpty) {
        _liveCameraIpController.text = cameraIp;
      } else {
        final cameraUrl = _dataSourceService.liveCameraUrl;
        if (cameraUrl.isNotEmpty) {
          _liveCameraIpController.text = _extractIpFromHttpUrl(cameraUrl);
        }
      }

      _rosbagRosUrlController.text = _dataSourceService.rosbagRosUrl;
      if (_dataSourceService.rosbagFile.isNotEmpty) {
        _selectedRosbag = _dataSourceService.rosbagFile.split('/').last;
      }

      _loopPlayback = _dataSourceService.rosbagLoop;
      _playbackRate = _dataSourceService.rosbagRate;
    });
  }

  String _extractIpFromUrl(String url) {
    final match = RegExp(r'ws://([^:]+)').firstMatch(url);
    return match?.group(1) ?? '';
  }

  String _extractIpFromHttpUrl(String url) {
    final match = RegExp(r'http://([^:]+)').firstMatch(url);
    return match?.group(1) ?? '';
  }

  Future<void> _loadAvailableOutputs() async {
    setState(() => _loadingRosbags = true);
    try {
      final files = await _rosbagPlayerService.listProcessedOutputs();
      if (!mounted) return;
      setState(() {
        _availableOutputs = files;
        _loadingRosbags = false;
        if (_selectedRosbag == null ||
            !_availableOutputs.contains(_selectedRosbag)) {
          if (_availableOutputs.isNotEmpty) {
            _selectedRosbag = _availableOutputs.first;
            _dataSourceService.setRosbagSettings(rosbagFile: _selectedRosbag);
          } else {
            _selectedRosbag = null;
          }
        }
      });
    } catch (_) {
      if (mounted) setState(() => _loadingRosbags = false);
    }
  }

  @override
  void dispose() {
    _pipelineService.removeListener(_onPipelineUpdated);
    _dataSourceService.removeListener(_onDataSourceUpdated);
    _liveIpController.dispose();
    _liveCameraIpController.dispose();
    _rosbagRosUrlController.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    _isLight = Theme.of(context).brightness == Brightness.light;
    final isPipelineRunning = _pipelineService.isRunning;

    return ListenableBuilder(
      listenable: _dataSourceService,
      builder: (context, _) {
        return Container(
          padding: const EdgeInsets.all(20),
          decoration: BoxDecoration(
            color: _cardBg,
            borderRadius: BorderRadius.circular(12),
            border: Border.all(color: _hairline, width: 1),
            boxShadow: _isLight
                ? const [
                    BoxShadow(
                      color: Color(0x0D000000),
                      blurRadius: 2,
                      offset: Offset(0, 1),
                    ),
                  ]
                : null,
          ),
          child: SingleChildScrollView(
            physics: const ClampingScrollPhysics(),
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                // 1. Status koneksi
                Row(
                  children: [
                    Text(
                      'Connection status',
                      style: TextStyle(
                        fontSize: 15,
                        fontWeight: FontWeight.w500,
                        color: _textPrimary,
                      ),
                    ),
                    const Spacer(),
                    _buildReconnectButton(),
                  ],
                ),
                const SizedBox(height: 12),
                _buildStatusRow(),
                const SizedBox(height: 20),

                // 2. Data source mode
                _buildSectionLabel('Data source mode'),
                const SizedBox(height: 8),
                _buildModeSelector(),
                const SizedBox(height: 20),
                Divider(color: _hairline, height: 1),
                const SizedBox(height: 20),

                // 3. Mode settings
                if (_dataSourceService.mode == DataSourceMode.live)
                  _buildLiveSettings()
                else ...[
                  _buildSectionLabel('Rosbag output playback'),
                  const SizedBox(height: 12),
                  _buildCompactTextField(
                    controller: _rosbagRosUrlController,
                    label: 'Local ROS Bridge',
                    hint: 'ws://localhost:9090',
                    icon: LucideIcons.globe,
                    isMono: true,
                  ),
                  const SizedBox(height: 12),
                  _buildOutputRosbagDropdown(),
                  const SizedBox(height: 12),
                  _buildPlaybackOptions(),
                  const SizedBox(height: 12),
                  _buildPlaybackControls(),
                  if (isPipelineRunning) ...[
                    const SizedBox(height: 12),
                    _buildPipelineLockBanner(),
                  ],
                  const SizedBox(height: 16),
                  Text(
                    'Only processed rosbag outputs from the right panel are listed here',
                    style: TextStyle(fontSize: 12, color: _textMuted),
                  ),
                  const SizedBox(height: 12),
                  _buildSaveButton(
                    onSave: isPipelineRunning ? null : _saveRosbagSettings,
                    disabledLabel: isPipelineRunning
                        ? 'Waiting for processing to finish'
                        : null,
                  ),
                ],
              ],
            ),
          ),
        );
      },
    );
  }

  Widget _buildReconnectButton() {
    return Material(
      color: Colors.transparent,
      child: InkWell(
        onTap: _handleManualReconnect,
        borderRadius: BorderRadius.circular(8),
        child: Container(
          height: 32,
          padding: const EdgeInsets.symmetric(horizontal: 10),
          decoration: BoxDecoration(
            color: _surfaceSubtle,
            borderRadius: BorderRadius.circular(8),
            border: Border.all(color: _hairline),
          ),
          child: Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              Icon(LucideIcons.refreshCw, size: 14, color: _textSecondary),
              const SizedBox(width: 6),
              Text(
                'Reconnect',
                style: TextStyle(
                  fontSize: 12,
                  fontWeight: FontWeight.w500,
                  color: _textPrimary,
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildStatusRow() {
    final isConnected = _isConnected || _rosService.isConnected;
    final isLive = _dataSourceService.mode == DataSourceMode.live;
    final isRosbagPlaying = _rosbagPlayerService.isPlaying;
    final dotColor = isConnected ? _positive : _warning;

    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 12),
      decoration: BoxDecoration(
        color: _surfaceSubtle,
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: _hairline),
      ),
      child: Row(
        children: [
          // Signature detail: crisp solid live status dot (tanpa glow/pulse)
          Container(
            width: 8,
            height: 8,
            decoration: BoxDecoration(
              color: dotColor,
              shape: BoxShape.circle,
            ),
          ),
          const SizedBox(width: 12),
          Expanded(
            child: Column(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                Text(
                  _dataSourceService.modeDisplayName,
                  style: TextStyle(
                    fontSize: 13,
                    fontWeight: FontWeight.w500,
                    color: _textPrimary,
                  ),
                ),
                const SizedBox(height: 2),
                Text(
                  !isLive && isRosbagPlaying
                      ? '${isConnected ? "Connected" : "Disconnected"} · Streaming'
                      : (isConnected ? 'Connected' : 'Disconnected'),
                  style: TextStyle(
                    fontSize: 12,
                    color: isConnected ? _positive : _warning,
                  ),
                ),
              ],
            ),
          ),
          Icon(
            isLive ? LucideIcons.car : LucideIcons.circlePlay,
            size: 16,
            color: _textMuted,
          ),
        ],
      ),
    );
  }

  Widget _buildSectionLabel(String label) {
    return Text(
      label,
      style: TextStyle(
        fontSize: 12,
        fontWeight: FontWeight.w500,
        color: _textSecondary,
      ),
    );
  }

  Widget _buildModeSelector() {
    return Row(
      children: [
        Expanded(
          child: _buildModeOption(
            mode: DataSourceMode.live,
            icon: LucideIcons.car,
            title: 'Live',
            subtitle: 'Vehicle stream',
          ),
        ),
        const SizedBox(width: 12),
        Expanded(
          child: _buildModeOption(
            mode: DataSourceMode.rosbag,
            icon: LucideIcons.circlePlay,
            title: 'Rosbag',
            subtitle: 'Output playback',
          ),
        ),
      ],
    );
  }

  Widget _buildModeOption({
    required DataSourceMode mode,
    required IconData icon,
    required String title,
    required String subtitle,
  }) {
    final isSelected = _dataSourceService.mode == mode;

    return Material(
      color: Colors.transparent,
      child: InkWell(
        onTap: () => _setMode(mode),
        borderRadius: BorderRadius.circular(8),
        child: AnimatedContainer(
          duration: const Duration(milliseconds: 150),
          curve: Curves.easeOutCubic,
          padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 10),
          decoration: BoxDecoration(
            color: isSelected ? _surfaceRaised : _surfaceSubtle,
            borderRadius: BorderRadius.circular(8),
            border: Border.all(
              color: isSelected ? _accent : _hairline,
              width: isSelected ? 1.5 : 1,
            ),
          ),
          child: Row(
            children: [
              Icon(
                icon,
                size: 16,
                color: isSelected ? _accent : _textMuted,
              ),
              const SizedBox(width: 10),
              Expanded(
                child: Column(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Text(
                      title,
                      style: TextStyle(
                        fontSize: 13,
                        fontWeight: FontWeight.w500,
                        color: _textPrimary,
                      ),
                    ),
                    const SizedBox(height: 2),
                    Text(
                      subtitle,
                      style: TextStyle(fontSize: 12, color: _textMuted),
                    ),
                  ],
                ),
              ),
              if (isSelected)
                Icon(LucideIcons.check, size: 16, color: _accent),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildLiveSettings() {
    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        _buildSectionLabel('Vehicle connection'),
        const SizedBox(height: 12),
        _buildQuickIpPresets(),
        const SizedBox(height: 12),
        _buildCompactTextField(
          controller: _liveIpController,
          label: 'Jetson IP (ROS Bridge)',
          hint: '192.168.1.101',
          icon: LucideIcons.server,
          isMono: true,
        ),
        const SizedBox(height: 12),
        _buildCompactTextField(
          controller: _liveCameraIpController,
          label: 'Camera IP (ZED 2i / Laptop)',
          hint: '192.168.1.100',
          icon: LucideIcons.camera,
          isMono: true,
        ),
        const SizedBox(height: 12),
        _buildGeneratedUrlsInfo(),
        const SizedBox(height: 16),
        _buildSaveButton(onSave: _saveLiveSettings),
      ],
    );
  }

  Widget _buildGeneratedUrlsInfo() {
    final jetsonIp = _liveIpController.text.trim();
    final cameraIp = _liveCameraIpController.text.trim();

    return Container(
      padding: const EdgeInsets.all(12),
      decoration: BoxDecoration(
        color: _surfaceSubtle,
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: _hairline),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Text(
            'Active endpoints',
            style: TextStyle(
              fontSize: 12,
              fontWeight: FontWeight.w500,
              color: _textSecondary,
            ),
          ),
          const SizedBox(height: 8),
          _buildUrlRow(
            'ROS',
            jetsonIp.isNotEmpty
                ? 'ws://$jetsonIp:9090'
                : 'ws://[jetson-ip]:9090',
          ),
          const SizedBox(height: 4),
          _buildUrlRow(
            'Camera',
            cameraIp.isNotEmpty
                ? 'http://$cameraIp:8080/stream?topic=/zed/...'
                : 'http://[camera-ip]:8080/stream?topic=...',
          ),
        ],
      ),
    );
  }

  Widget _buildUrlRow(String label, String url) {
    return Row(
      children: [
        SizedBox(
          width: 56,
          child: Text(
            label,
            style: TextStyle(fontSize: 12, color: _textMuted),
          ),
        ),
        Expanded(
          child: Text(
            url,
            style: TextStyle(
              fontSize: 12,
              color: _textPrimary,
              fontFamily: 'monospace',
            ),
            overflow: TextOverflow.ellipsis,
          ),
        ),
      ],
    );
  }

  Widget _buildQuickIpPresets() {
    return Wrap(
      spacing: 8,
      runSpacing: 8,
      children: [
        _buildPresetChip('Laptop · 192.168.1.100', '192.168.1.100'),
        _buildPresetChip('VEPTRON Car · 192.168.4.1', '192.168.4.1'),
        _buildPresetChip('Local · localhost', 'localhost'),
      ],
    );
  }

  Widget _buildPresetChip(String label, String ip) {
    return Material(
      color: Colors.transparent,
      child: InkWell(
        onTap: () {
          setState(() => _liveIpController.text = ip);
          _showNotification(
            'Preset IP applied: $ip',
            title: 'IP preset',
            kind: NotificationKind.info,
          );
        },
        borderRadius: BorderRadius.circular(6),
        child: Container(
          height: 32,
          padding: const EdgeInsets.symmetric(horizontal: 10),
          decoration: BoxDecoration(
            color: _surfaceSubtle,
            borderRadius: BorderRadius.circular(6),
            border: Border.all(color: _hairline),
          ),
          child: Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              Text(
                label,
                style: TextStyle(
                  fontSize: 12,
                  fontWeight: FontWeight.w400,
                  color: _textSecondary,
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildOutputRosbagDropdown() {
    final isPipelineRunning = _pipelineService.isRunning;

    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Row(
          children: [
            Text(
              'Rosbag output file',
              style: TextStyle(
                fontSize: 12,
                fontWeight: FontWeight.w500,
                color: _textSecondary,
              ),
            ),
            const Spacer(),
            Material(
              color: Colors.transparent,
              child: InkWell(
                onTap: _loadAvailableOutputs,
                borderRadius: BorderRadius.circular(6),
                child: Padding(
                  padding: const EdgeInsets.all(6),
                  child: _loadingRosbags
                      ? SizedBox(
                          width: 14,
                          height: 14,
                          child: CircularProgressIndicator(
                            strokeWidth: 1.5,
                            color: _textMuted,
                          ),
                        )
                      : Icon(
                          LucideIcons.refreshCw,
                          size: 14,
                          color: _textMuted,
                        ),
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
            color: _surfaceSubtle,
            borderRadius: BorderRadius.circular(8),
            border: Border.all(color: _hairline),
          ),
          child: Row(
            children: [
              Icon(LucideIcons.folderOutput, size: 16, color: _textMuted),
              const SizedBox(width: 8),
              Expanded(
                child: _availableOutputs.isEmpty
                    ? Text(
                        _loadingRosbags
                            ? 'Scanning rosbag outputs'
                            : 'No rosbag outputs yet',
                        style: TextStyle(fontSize: 13, color: _textMuted),
                        overflow: TextOverflow.ellipsis,
                      )
                    : DropdownButtonHideUnderline(
                        child: DropdownButton<String>(
                          isExpanded: true,
                          value: _availableOutputs.contains(_selectedRosbag)
                              ? _selectedRosbag
                              : null,
                          hint: Text(
                            'Select rosbag output',
                            style: TextStyle(fontSize: 13, color: _textMuted),
                          ),
                          style: TextStyle(fontSize: 13, color: _textPrimary),
                          dropdownColor: _cardBg,
                          items: _availableOutputs.map((file) {
                            return DropdownMenuItem(
                              value: file,
                              child: Row(
                                children: [
                                  Expanded(
                                    child: Text(
                                      file,
                                      overflow: TextOverflow.ellipsis,
                                      style: TextStyle(
                                        fontSize: 13,
                                        color: _textPrimary,
                                      ),
                                    ),
                                  ),
                                  const SizedBox(width: 8),
                                  Text(
                                    'ready',
                                    style: TextStyle(
                                      fontSize: 12,
                                      fontFamily: 'monospace',
                                      color: _positive,
                                    ),
                                  ),
                                ],
                              ),
                            );
                          }).toList(),
                          onChanged: isPipelineRunning
                              ? null
                              : (value) {
                                  setState(() => _selectedRosbag = value);
                                  if (value != null) {
                                    _dataSourceService.setRosbagSettings(
                                      rosbagFile: value,
                                    );
                                  }
                                },
                        ),
                      ),
              ),
            ],
          ),
        ),
      ],
    );
  }

  Widget _buildPipelineLockBanner() {
    return Container(
      padding: const EdgeInsets.all(12),
      decoration: BoxDecoration(
        color: _warning.withValues(alpha: 0.08),
        borderRadius: BorderRadius.circular(8),
        border: Border.all(color: _warning.withValues(alpha: 0.3)),
      ),
      child: Row(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Icon(LucideIcons.triangleAlert, size: 16, color: _warning),
          const SizedBox(width: 8),
          Expanded(
            child: Text(
              'Rosbag processing is running on the right panel. Play and Save are temporarily disabled to keep the app stable.',
              style: TextStyle(
                fontSize: 12,
                color: _warning,
                height: 1.4,
              ),
            ),
          ),
        ],
      ),
    );
  }

  Widget _buildPlaybackOptions() {
    return Row(
      children: [
        Expanded(
          child: InkWell(
            onTap: () => setState(() => _loopPlayback = !_loopPlayback),
            borderRadius: BorderRadius.circular(8),
            child: Container(
              height: 40,
              padding: const EdgeInsets.symmetric(horizontal: 12),
              decoration: BoxDecoration(
                color: _surfaceSubtle,
                borderRadius: BorderRadius.circular(8),
                border: Border.all(
                  color: _loopPlayback
                      ? _accent.withValues(alpha: 0.5)
                      : _hairline,
                ),
              ),
              child: Row(
                children: [
                  Icon(
                    _loopPlayback
                        ? LucideIcons.squareCheck
                        : LucideIcons.square,
                    size: 16,
                    color: _loopPlayback ? _accent : _textMuted,
                  ),
                  const SizedBox(width: 8),
                  Expanded(
                    child: Text(
                      'Loop playback',
                      style: TextStyle(
                        fontSize: 13,
                        color: _loopPlayback ? _textPrimary : _textSecondary,
                      ),
                      overflow: TextOverflow.ellipsis,
                    ),
                  ),
                ],
              ),
            ),
          ),
        ),
        const SizedBox(width: 12),
        Expanded(
          child: Container(
            height: 40,
            padding: const EdgeInsets.symmetric(horizontal: 12),
            decoration: BoxDecoration(
              color: _surfaceSubtle,
              borderRadius: BorderRadius.circular(8),
              border: Border.all(color: _hairline),
            ),
            child: Row(
              children: [
                Icon(LucideIcons.gauge, size: 16, color: _textMuted),
                const SizedBox(width: 8),
                Text(
                  'Speed',
                  style: TextStyle(fontSize: 12, color: _textMuted),
                ),
                const SizedBox(width: 8),
                Expanded(
                  child: DropdownButtonHideUnderline(
                    child: DropdownButton<double>(
                      isExpanded: true,
                      isDense: true,
                      value: _playbackRate,
                      style: TextStyle(
                        fontSize: 13,
                        fontFamily: 'monospace',
                        fontFeatures: const [FontFeature.tabularFigures()],
                        color: _textPrimary,
                      ),
                      dropdownColor: _cardBg,
                      items: const [0.25, 0.5, 1.0, 1.5, 2.0].map((rate) {
                        return DropdownMenuItem(
                          value: rate,
                          child: Text('${rate}x'),
                        );
                      }).toList(),
                      onChanged: (value) {
                        if (value != null) {
                          setState(() => _playbackRate = value);
                        }
                      },
                    ),
                  ),
                ),
              ],
            ),
          ),
        ),
      ],
    );
  }

  Widget _buildPlaybackControls() {
    return ListenableBuilder(
      listenable: _rosbagPlayerService,
      builder: (context, _) {
        final isPlaying = _rosbagPlayerService.isPlaying;
        final isLoading = _rosbagPlayerService.isLoading;
        final isPipelineRunning = _pipelineService.isRunning;
        final statusMessage = _rosbagPlayerService.statusMessage;
        final hasRosbag =
            _selectedRosbag != null && _selectedRosbag!.isNotEmpty;

        return Container(
          padding: const EdgeInsets.all(12),
          decoration: BoxDecoration(
            color: _surfaceSubtle,
            borderRadius: BorderRadius.circular(8),
            border: Border.all(
              color: isPlaying ? _positive.withValues(alpha: 0.4) : _hairline,
            ),
          ),
          child: Row(
            children: [
              Expanded(
                child: Column(
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Text(
                      isPlaying ? 'Now playing' : 'Playback control',
                      style: TextStyle(
                        fontSize: 13,
                        fontWeight: FontWeight.w500,
                        color: isPlaying ? _positive : _textPrimary,
                      ),
                    ),
                    const SizedBox(height: 2),
                    Text(
                      statusMessage.isNotEmpty
                          ? statusMessage
                          : (hasRosbag
                              ? _selectedRosbag!
                              : 'Select a rosbag output above'),
                      style: TextStyle(fontSize: 12, color: _textMuted),
                      overflow: TextOverflow.ellipsis,
                    ),
                  ],
                ),
              ),
              const SizedBox(width: 12),
              if (isLoading)
                SizedBox(
                  width: 20,
                  height: 20,
                  child: CircularProgressIndicator(
                    strokeWidth: 2,
                    color: _accent,
                  ),
                )
              else ...[
                _buildPlaybackButton(
                  icon: isPlaying ? LucideIcons.pause : LucideIcons.play,
                  label: isPlaying ? 'Pause' : 'Play',
                  isPrimary: true,
                  enabled: hasRosbag && !isPipelineRunning,
                  onTap: _handlePlayPause,
                ),
                const SizedBox(width: 8),
                _buildPlaybackButton(
                  icon: LucideIcons.square,
                  label: 'Stop',
                  isPrimary: false,
                  enabled: isPlaying,
                  onTap: _handleStop,
                ),
              ],
            ],
          ),
        );
      },
    );
  }

  Widget _buildPlaybackButton({
    required IconData icon,
    required String label,
    required bool isPrimary,
    required bool enabled,
    required VoidCallback onTap,
  }) {
    final bg = !enabled
        ? _surfaceRaised
        : (isPrimary ? _primaryBtnBg : _cardBg);
    final fg = !enabled
        ? _textMuted
        : (isPrimary ? _primaryBtnFg : _textPrimary);

    return Material(
      color: Colors.transparent,
      child: InkWell(
        onTap: enabled ? onTap : null,
        borderRadius: BorderRadius.circular(8),
        child: Container(
          height: 36,
          padding: const EdgeInsets.symmetric(horizontal: 12),
          decoration: BoxDecoration(
            color: bg,
            borderRadius: BorderRadius.circular(8),
            border: isPrimary ? null : Border.all(color: _hairline),
          ),
          child: Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              Icon(icon, size: 14, color: fg),
              const SizedBox(width: 6),
              Text(
                label,
                style: TextStyle(
                  fontSize: 13,
                  fontWeight: FontWeight.w500,
                  color: fg,
                ),
              ),
            ],
          ),
        ),
      ),
    );
  }

  Widget _buildCompactTextField({
    required TextEditingController controller,
    required String label,
    required String hint,
    required IconData icon,
    bool isMono = false,
  }) {
    return Column(
      crossAxisAlignment: CrossAxisAlignment.start,
      children: [
        Text(
          label,
          style: TextStyle(
            fontSize: 12,
            fontWeight: FontWeight.w500,
            color: _textSecondary,
          ),
        ),
        const SizedBox(height: 8),
        SizedBox(
          height: 40,
          child: TextField(
            controller: controller,
            style: TextStyle(
              fontSize: 13,
              fontFamily: isMono ? 'monospace' : null,
              color: _textPrimary,
            ),
            decoration: InputDecoration(
              hintText: hint,
              hintStyle: TextStyle(
                fontSize: 13,
                fontFamily: isMono ? 'monospace' : null,
                color: _textMuted,
              ),
              prefixIcon: Padding(
                padding: const EdgeInsets.only(left: 12, right: 8),
                child: Icon(icon, size: 16, color: _textMuted),
              ),
              prefixIconConstraints: const BoxConstraints(minWidth: 0),
              filled: true,
              fillColor: _surfaceSubtle,
              border: OutlineInputBorder(
                borderRadius: BorderRadius.circular(8),
                borderSide: BorderSide(color: _hairline),
              ),
              enabledBorder: OutlineInputBorder(
                borderRadius: BorderRadius.circular(8),
                borderSide: BorderSide(color: _hairline),
              ),
              focusedBorder: OutlineInputBorder(
                borderRadius: BorderRadius.circular(8),
                borderSide: BorderSide(color: _accent, width: 1.5),
              ),
              contentPadding: const EdgeInsets.symmetric(
                horizontal: 12,
                vertical: 10,
              ),
            ),
          ),
        ),
      ],
    );
  }

  Widget _buildSaveButton({VoidCallback? onSave, String? disabledLabel}) {
    return SizedBox(
      width: double.infinity,
      height: 40,
      child: ElevatedButton(
        onPressed: onSave,
        style: ElevatedButton.styleFrom(
          backgroundColor: _primaryBtnBg,
          foregroundColor: _primaryBtnFg,
          disabledBackgroundColor: _surfaceRaised,
          disabledForegroundColor: _textMuted,
          elevation: 0,
          shape: RoundedRectangleBorder(borderRadius: BorderRadius.circular(8)),
        ),
        child: Row(
          mainAxisAlignment: MainAxisAlignment.center,
          children: [
            Icon(
              onSave == null ? LucideIcons.lock : LucideIcons.save,
              size: 16,
            ),
            const SizedBox(width: 8),
            Text(
              disabledLabel ?? 'Save & apply',
              style: const TextStyle(fontSize: 13, fontWeight: FontWeight.w500),
            ),
          ],
        ),
      ),
    );
  }

  // Actions
  Future<void> _setMode(DataSourceMode mode) async {
    _rosService.disconnect();
    await Future.delayed(const Duration(milliseconds: 500));
    await _dataSourceService.setMode(mode);
    _reconnect();
  }

  void _reconnect() {
    _rosService.disconnect();
    Future.delayed(const Duration(milliseconds: 300), () {
      _rosService.reconnect(_dataSourceService.currentRosUrl);
    });
  }

  Future<void> _handleManualReconnect() async {
    _showNotification(
      'Connecting to ${_dataSourceService.currentRosUrl}',
      title: 'Connecting',
      kind: NotificationKind.info,
    );
    _reconnect();
    await Future.delayed(const Duration(seconds: 2));
    if (!mounted) return;
    if (_rosService.isConnected) {
      _showNotification(
        'Connected to ROS Bridge',
        title: 'Connected',
        kind: NotificationKind.success,
      );
    } else {
      _showNotification(
        'Connection failed. Check that rosbridge is running.',
        title: 'Connection failed',
        kind: NotificationKind.error,
      );
    }
  }

  Future<void> _handlePlayPause() async {
    if (_pipelineService.isRunning) {
      _showNotification(
        'Wait for rosbag processing to finish before starting playback',
        title: 'Processing in progress',
        kind: NotificationKind.warning,
      );
      return;
    }

    if (_rosbagPlayerService.isPlaying) {
      await _rosbagPlayerService.stop();
      _rosService.setStreamingActive(false);
    } else {
      if (!_rosService.isConnected) {
        _showNotification(
          'ROS Bridge is not connected. Start rosbridge and press Save & apply first.',
          title: 'Not connected',
          kind: NotificationKind.warning,
        );
        return;
      }

      if (_selectedRosbag == null || _selectedRosbag!.isEmpty) {
        _showNotification(
          'Select a rosbag output file first',
          title: 'No output selected',
          kind: NotificationKind.warning,
        );
        return;
      }

      await _dataSourceService.setRosbagSettings(
        rosbagFile: _selectedRosbag,
        loop: _loopPlayback,
        rate: _playbackRate,
      );

      final success = await _rosbagPlayerService.play(
        rosbagFile: _selectedRosbag!,
        loop: _loopPlayback,
        rate: _playbackRate,
      );

      if (!mounted) return;
      if (success) {
        _rosService.setStreamingActive(true);
        _showNotification(
          'Playing $_selectedRosbag (${_playbackRate}x)',
          title: 'Playback started',
          kind: NotificationKind.success,
        );
      } else {
        _showNotification(
          'Playback failed: ${_rosbagPlayerService.lastError}',
          title: 'Playback failed',
          kind: NotificationKind.error,
        );
      }
    }
  }

  Future<void> _handleStop() async {
    await _rosbagPlayerService.stop();
    _rosService.setStreamingActive(false);
    if (!mounted) return;
    _showNotification(
      'Stream playback stopped',
      title: 'Playback stopped',
      kind: NotificationKind.info,
    );
  }

  Future<void> _saveLiveSettings() async {
    final jetsonIp = _liveIpController.text.trim();
    final cameraIp = _liveCameraIpController.text.trim();

    if (jetsonIp.isEmpty || cameraIp.isEmpty) {
      _showNotification(
        'Enter both Jetson IP and Camera IP',
        title: 'Incomplete input',
        kind: NotificationKind.warning,
      );
      return;
    }

    final rosUrl = 'ws://$jetsonIp:9090';
    await _dataSourceService.setLiveUrls(rosUrl: rosUrl, cameraIp: cameraIp);

    if (_dataSourceService.mode == DataSourceMode.live) {
      _showNotification(
        'Connecting to Jetson ($jetsonIp)',
        title: 'Connecting',
        kind: NotificationKind.info,
      );
      _reconnect();
      await Future.delayed(const Duration(seconds: 2));
      if (!mounted) return;
      if (_rosService.isConnected) {
        _rosService.setStreamingActive(true);
        _showNotification(
          'Connected to ROS ($jetsonIp) and Camera ($cameraIp)',
          title: 'Connected',
          kind: NotificationKind.success,
        );
      } else {
        _rosService.setStreamingActive(false);
        _showNotification(
          'Connection failed. Check Jetson IP and port.',
          title: 'Connection failed',
          kind: NotificationKind.error,
        );
      }
    } else if (mounted) {
      _showNotification(
        'Live connection settings saved',
        title: 'Settings saved',
        kind: NotificationKind.success,
      );
    }
  }

  Future<void> _saveRosbagSettings() async {
    if (_pipelineService.isRunning) {
      _showNotification(
        'Rosbag processing is running. Save & apply is temporarily disabled.',
        title: 'Processing in progress',
        kind: NotificationKind.warning,
      );
      return;
    }

    final rosUrl = _rosbagRosUrlController.text.trim();
    if (rosUrl.isEmpty || !rosUrl.startsWith('ws://')) {
      _showNotification(
        'ROS Bridge URL must start with ws://',
        title: 'Invalid URL format',
        kind: NotificationKind.warning,
      );
      return;
    }

    await _dataSourceService.setRosbagSettings(
      rosUrl: rosUrl,
      rosbagFile: _selectedRosbag,
      loop: _loopPlayback,
      rate: _playbackRate,
    );

    if (_dataSourceService.mode == DataSourceMode.rosbag) {
      _showNotification(
        'Connecting to $rosUrl',
        title: 'Connecting',
        kind: NotificationKind.info,
      );
      _reconnect();
      await Future.delayed(const Duration(seconds: 2));
      if (!mounted) return;
      if (_rosService.isConnected) {
        _rosService.setStreamingActive(true);
        _showNotification(
          'Connected to ROS Bridge (${_playbackRate}x)',
          title: 'Settings applied',
          kind: NotificationKind.success,
        );
      } else {
        _rosService.setStreamingActive(false);
        _showNotification(
          'Connection failed. Check that rosbridge is running.',
          title: 'Connection failed',
          kind: NotificationKind.error,
        );
      }
    } else if (mounted) {
      _showNotification(
        'Rosbag settings saved',
        title: 'Settings saved',
        kind: NotificationKind.success,
      );
    }
  }

  void _showNotification(
    String message, {
    required String title,
    required NotificationKind kind,
    Duration duration = const Duration(seconds: 3),
  }) {
    if (!mounted) return;
    CenterNotification.show(
      context,
      title: title,
      message: message,
      kind: kind,
      duration: duration,
    );
  }
}
