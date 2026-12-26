import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'package:flutter/foundation.dart';
import 'package:flutter_dotenv/flutter_dotenv.dart';
import 'rosbag_player_service.dart';

/// Backend eksekusi untuk menjalankan pipeline pemrosesan rosbag
enum PipelineBackend {
  auto,
  localVenv,
  dockerGpu,
}

/// Status masing-masing fase pipeline (1 -> 9)
enum PhaseStatus {
  pending,
  running,
  done,
  skipped,
  failed,
}

/// Status keseluruhan eksekusi pipeline
enum PipelineRunState {
  idle,
  running,
  completed,
  failed,
  cancelled,
}

/// Metadata & status satu fase pipeline
class PipelinePhaseInfo {
  final String id;
  final String title;
  final String subtitle;
  PhaseStatus status;
  double? durationSeconds;
  int nOk;
  int nWarn;
  int nFail;
  String? errorMessage;
  List<String> failedItems;

  PipelinePhaseInfo({
    required this.id,
    required this.title,
    required this.subtitle,
    this.status = PhaseStatus.pending,
    this.durationSeconds,
    this.nOk = 0,
    this.nWarn = 0,
    this.nFail = 0,
    this.errorMessage,
    List<String>? failedItems,
  }) : failedItems = failedItems ?? [];

  void reset() {
    status = PhaseStatus.pending;
    durationSeconds = null;
    nOk = 0;
    nWarn = 0;
    nFail = 0;
    errorMessage = null;
    failedItems = [];
  }
}

/// Service singleton untuk otomasi & monitoring pipeline pemrosesan rosbag (Fase 1-9).
/// State tetap hidup walau user berpindah halaman dari Settings ke halaman lain.
class RosbagPipelineService extends ChangeNotifier {
  static final RosbagPipelineService _instance =
      RosbagPipelineService._internal();
  factory RosbagPipelineService() => _instance;
  RosbagPipelineService._internal() {
    _phases = _createInitialPhases();
  }

  static const String _eventPrefix = '@@PIPELINE_EVENT@@ ';
  static const String dockerImageName = 'veptron-rosbag-pipeline:latest';
  static const String _dockerRunContainerName = 'veptron-rosbag-pipeline-run';
  static const int _maxLogLines = 300;

  static List<PipelinePhaseInfo> _createInitialPhases() => [
        PipelinePhaseInfo(
          id: '1',
          title: 'Extract & sync',
          subtitle: 'Extract LiDAR, RGB, depth, IMU, and GPS from .bag',
        ),
        PipelinePhaseInfo(
          id: '2',
          title: 'Calibration',
          subtitle: 'Extrinsic calibration from LiDAR to ZED camera',
        ),
        PipelinePhaseInfo(
          id: '1b',
          title: 'Waypoints',
          subtitle: 'GPS trajectory and heading estimation',
        ),
        PipelinePhaseInfo(
          id: '3',
          title: '3D object detection',
          subtitle: 'YOLO11 detection and 3D bounding box fusion',
        ),
        PipelinePhaseInfo(
          id: '4',
          title: 'LiDAR segmentation',
          subtitle: 'Semantic segmentation of LiDAR point clouds',
        ),
        PipelinePhaseInfo(
          id: '5',
          title: 'BEV payload',
          subtitle: 'Build /bev/frame stream payloads',
        ),
        PipelinePhaseInfo(
          id: '6',
          title: 'Road camera (SegFormer)',
          subtitle: 'Camera-based road surface segmentation',
        ),
        PipelinePhaseInfo(
          id: '6b',
          title: 'RGB-D CamCloud',
          subtitle: 'Segmented RGB-D camera point clouds',
        ),
        PipelinePhaseInfo(
          id: '7',
          title: 'Road mask fusion',
          subtitle: 'Fuse LiDAR and camera road masks',
        ),
        PipelinePhaseInfo(
          id: '8',
          title: 'Road polygon',
          subtitle: 'Evidence-based road polygon reconstruction',
        ),
        PipelinePhaseInfo(
          id: '9',
          title: 'Road scene v4',
          subtitle: 'Export final scene contract for dashboard playback',
        ),
      ];

  // State
  late List<PipelinePhaseInfo> _phases;
  List<PipelinePhaseInfo> get phases => List.unmodifiable(_phases);

  PipelineRunState _runState = PipelineRunState.idle;
  PipelineRunState get runState => _runState;
  bool get isRunning => _runState == PipelineRunState.running;

  PipelineBackend _selectedBackend = PipelineBackend.auto;
  PipelineBackend get selectedBackend => _selectedBackend;

  // Environment capabilities
  bool _envChecked = false;
  bool get envChecked => _envChecked;
  bool _hasLocalVenv = false;
  bool get hasLocalVenv => _hasLocalVenv;
  bool _hasDocker = false;
  bool get hasDocker => _hasDocker;
  bool _hasDockerImage = false;
  bool get hasDockerImage => _hasDockerImage;
  bool _isJetson = false;
  bool get isJetson => _isJetson;

  // Active target
  String? _selectedBag;
  String? get selectedBag => _selectedBag;

  String? _targetOutputName;
  String? get targetOutputName => _targetOutputName;

  String? _lastCompletedOutputName;
  String? get lastCompletedOutputName => _lastCompletedOutputName;

  String? _currentPhaseId;
  String? get currentPhaseId => _currentPhaseId;

  String? _failedPhaseId;
  String? get failedPhaseId => _failedPhaseId;

  String _lastError = '';
  String get lastError => _lastError;

  // Timing
  DateTime? _runStartedAt;
  DateTime? _phaseStartedAt;
  double _elapsedSeconds = 0;
  double get elapsedSeconds => _elapsedSeconds;
  double _currentPhaseElapsedSeconds = 0;
  double get currentPhaseElapsedSeconds => _currentPhaseElapsedSeconds;

  // Upload state
  bool _isUploading = false;
  bool get isUploading => _isUploading;
  double _uploadProgress = 0.0;
  double get uploadProgress => _uploadProgress;

  // Console logs
  final List<String> _logs = [];
  List<String> get logs => List.unmodifiable(_logs);

  // Process & timers
  Process? _process;
  Timer? _elapsedTimer;
  bool _cancelRequested = false;

  // Completion notification counter (untuk trigger refresh di DataSourceSection)
  int _completionCounter = 0;
  int get completionCounter => _completionCounter;

  /// Ekstrak nama file/folder terakhir secara lintas platform (`/` dan `\`).
  static String baseName(String path) {
    final parts = path.split(RegExp(r'[/\\]')).where((s) => s.isNotEmpty);
    return parts.isEmpty ? '' : parts.last;
  }

  /// Gabungkan path secara lintas platform.
  static String joinPath(String a, String b) {
    final sep = Platform.pathSeparator;
    final cleanA = a.replaceAll(RegExp(r'[/\\]+$'), '');
    final cleanB = b.replaceAll(RegExp(r'^[/\\]+'), '');
    return '$cleanA$sep$cleanB';
  }

  /// Membaca path Python kustom dari `.env` (`PIPELINE_PYTHON`) atau environment variable.
  static String? resolveConfiguredPython() {
    String? configured;
    try {
      configured = dotenv.env['PIPELINE_PYTHON']?.trim();
    } catch (_) {}
    configured ??= Platform.environment['PIPELINE_PYTHON']?.trim();
    if (configured != null && configured.isNotEmpty) {
      final clean = configured.replaceAll('"', '').trim();
      if (File(clean).existsSync()) {
        return File(clean).absolute.path;
      }
    }
    return null;
  }

  /// Mencari executable Python di dalam `pipeline/venv` (Windows & Linux/macOS).
  static String? resolveVenvPython(String pipelineDir) {
    final configured = resolveConfiguredPython();
    if (configured != null) return configured;

    final candidates = Platform.isWindows
        ? [
            joinPath(pipelineDir, r'venv\Scripts\python.exe'),
            joinPath(pipelineDir, r'.venv\Scripts\python.exe'),
          ]
        : [
            joinPath(pipelineDir, 'venv/bin/python3'),
            joinPath(pipelineDir, 'venv/bin/python'),
            joinPath(pipelineDir, '.venv/bin/python3'),
          ];
    for (final p in candidates) {
      if (File(p).existsSync()) return File(p).absolute.path;
    }
    return null;
  }

  /// Mengembalikan executable Python terbaik (`PIPELINE_PYTHON` -> venv lokal -> Python sistem).
  static String resolvePythonExecutable(String pipelineDir) {
    final venvPy = resolveVenvPython(pipelineDir);
    if (venvPy != null) return venvPy;
    return Platform.isWindows ? 'python' : 'python3';
  }

  /// Menemukan direktori `pipeline/` di dalam project `dashboard-veptron`.
  static String resolvePipelineDir() {
    final exeDir = File(Platform.resolvedExecutable).parent;
    final candidates = <String>[
      joinPath(Directory.current.path, 'pipeline'),
      joinPath(exeDir.path, 'pipeline'),
    ];

    // Naik hingga 6 level dari folder executable (mis. build/windows/x64/runner/Debug)
    var cur = exeDir;
    for (int i = 0; i < 6; i++) {
      final parent = cur.parent;
      if (parent.path == cur.path) break;
      candidates.add(joinPath(parent.path, 'pipeline'));
      cur = parent;
    }

    candidates.addAll([
      '/home/mevi/dashboard-veptron/pipeline',
      'pipeline',
    ]);

    for (final p in candidates) {
      if (Directory(p).existsSync() &&
          File(joinPath(p, 'run_pipeline.py')).existsSync()) {
        return Directory(p).absolute.path;
      }
    }
    for (final p in candidates) {
      if (Directory(p).existsSync()) {
        return Directory(p).absolute.path;
      }
    }
    return joinPath(Directory.current.path, 'pipeline');
  }

  static String resolveRosbagsDir() => joinPath(resolvePipelineDir(), 'rosbags');
  static String resolveOutputsDir() => joinPath(resolvePipelineDir(), 'outputs');

  /// Mengonversi nama file .bag menjadi nama folder output standar yang rapi.
  /// Contoh: `Rosbag_Rute_03.bag` -> `output_rosbag_rute_03`
  static String outputFolderNameForBag(String bagFilename) {
    final name = baseName(bagFilename);
    final withoutExt = name.toLowerCase().endsWith('.bag')
        ? name.substring(0, name.length - 4)
        : name;
    final slug = withoutExt
        .toLowerCase()
        .replaceAll(RegExp(r'[^a-z0-9]+'), '_')
        .replaceAll(RegExp(r'_+'), '_')
        .replaceAll(RegExp(r'^_|_$'), '');
    if (slug.isEmpty) return 'output_rosbag';
    return slug.startsWith('output_') ? slug : 'output_$slug';
  }

  /// Backend efektif yang akan dipakai saat menjalankan pipeline
  PipelineBackend get effectiveBackend {
    if (_selectedBackend == PipelineBackend.localVenv) {
      return PipelineBackend.localVenv;
    }
    if (_selectedBackend == PipelineBackend.dockerGpu) {
      return PipelineBackend.dockerGpu;
    }
    // Auto: gunakan local venv jika tersedia (startup cepat di Jetson),
    // atau Docker jika image sudah di-build
    if (_hasLocalVenv) return PipelineBackend.localVenv;
    if (_hasDockerImage) return PipelineBackend.dockerGpu;
    return PipelineBackend.localVenv;
  }

  int get completedPhaseCount => _phases
      .where(
        (p) => p.status == PhaseStatus.done || p.status == PhaseStatus.skipped,
      )
      .length;

  double get overallProgress =>
      _phases.isEmpty ? 0.0 : completedPhaseCount / _phases.length;

  /// Fase pertama yang belum selesai (untuk fitur Resume / Retry)
  String? get firstIncompletePhaseId {
    for (final p in _phases) {
      if (p.status != PhaseStatus.done && p.status != PhaseStatus.skipped) {
        return p.id;
      }
    }
    return null;
  }

  void setBackend(PipelineBackend backend) {
    if (_selectedBackend == backend) return;
    _selectedBackend = backend;
    notifyListeners();
  }

  /// Deteksi kesiapan environment lokal (venv / Python sistem) dan Docker GPU
  Future<void> detectEnvironment() async {
    final pipelineDir = resolvePipelineDir();
    _hasLocalVenv = resolveVenvPython(pipelineDir) != null;
    if (!_hasLocalVenv) {
      // Fallback: cek apakah Python global/sistem sudah punya paket inti pipeline
      try {
        final py = Platform.isWindows ? 'python' : 'python3';
        final check = await Process.run(
          py,
          ['-c', 'import torch, rosbags, roslibpy'],
        );
        _hasLocalVenv = check.exitCode == 0;
      } catch (_) {
        _hasLocalVenv = false;
      }
    }
    _isJetson = Platform.isLinux && File('/etc/nv_tegra_release').existsSync();

    try {
      final dockerVer = await Process.run('docker', ['--version']);
      _hasDocker = dockerVer.exitCode == 0;
    } catch (_) {
      _hasDocker = false;
    }

    if (_hasDocker) {
      try {
        final imgCheck = await Process.run(
          'docker',
          ['image', 'inspect', dockerImageName],
        );
        _hasDockerImage = imgCheck.exitCode == 0;
      } catch (_) {
        _hasDockerImage = false;
      }
    } else {
      _hasDockerImage = false;
    }

    _envChecked = true;
    notifyListeners();
  }

  /// Daftar file .bag mentah di `pipeline/rosbags/`
  Future<List<String>> listRawRosbags() async {
    final dir = Directory(resolveRosbagsDir());
    if (!await dir.exists()) return [];
    final files = await dir
        .list()
        .where((e) => e is File && e.path.toLowerCase().endsWith('.bag'))
        .map((e) => baseName(e.path))
        .toList();
    files.sort();
    return files;
  }

  /// Daftar folder output yang sudah selesai (memiliki `fase9_road_scene` atau `fase5_payload`)
  Future<List<String>> listProcessedOutputs() async {
    final dir = Directory(resolveOutputsDir());
    if (!await dir.exists()) return [];
    final results = <String>[];
    await for (final ent in dir.list()) {
      if (ent is Directory) {
        final name = baseName(ent.path);
        final hasScene =
            await Directory(joinPath(ent.path, 'fase9_road_scene')).exists();
        final hasPayload =
            await Directory(joinPath(ent.path, 'fase5_payload')).exists();
        if (hasScene || hasPayload) {
          results.add(name);
        }
      }
    }
    results.sort();
    return results;
  }

  /// Memilih file .bag dan membaca checkpoint existing di folder output target
  Future<void> selectBag(String? bagFilename) async {
    if (isRunning) return;
    _selectedBag = bagFilename;
    if (bagFilename == null || bagFilename.isEmpty) {
      _targetOutputName = null;
      for (final p in _phases) {
        p.reset();
      }
      _runState = PipelineRunState.idle;
      _failedPhaseId = null;
      _lastError = '';
      notifyListeners();
      return;
    }

    _targetOutputName = outputFolderNameForBag(bagFilename);
    await inspectExistingCheckpoints(_targetOutputName!);
  }

  /// Memeriksa `checkpoints/fase<id>_report.json` yang sudah ada di folder output
  Future<void> inspectExistingCheckpoints(String outputName) async {
    if (isRunning) return;
    final outDir = joinPath(resolveOutputsDir(), outputName);
    final ckDir = Directory(joinPath(outDir, 'checkpoints'));

    for (final p in _phases) {
      p.reset();
    }
    _failedPhaseId = null;
    _lastError = '';

    if (!await ckDir.exists()) {
      _runState = PipelineRunState.idle;
      notifyListeners();
      return;
    }

    int doneCount = 0;
    for (final phase in _phases) {
      final reportFile = File('${ckDir.path}/fase${phase.id}_report.json');
      if (!await reportFile.exists()) continue;
      try {
        final data =
            jsonDecode(await reportFile.readAsString()) as Map<String, dynamic>;
        final items = (data['items'] as List?) ?? [];
        final nFail = (data['n_fail'] as num?)?.toInt() ?? 0;
        final nWarn = (data['n_warn'] as num?)?.toInt() ?? 0;
        final nOk = items.where((it) => it['status'] == 'OK').length;

        phase.nOk = nOk;
        phase.nWarn = nWarn;
        phase.nFail = nFail;
        if (nFail > 0) {
          phase.status = PhaseStatus.failed;
          phase.failedItems = items
              .where((it) => it['status'] == 'FAIL')
              .map((it) => '${it['name']}: ${it['detail']}')
              .toList();
          phase.errorMessage = '$nFail checkpoint gagal';
          _failedPhaseId = phase.id;
        } else {
          phase.status = PhaseStatus.done;
          doneCount++;
        }
      } catch (_) {}
    }

    if (_failedPhaseId != null) {
      _runState = PipelineRunState.failed;
    } else if (doneCount == _phases.length) {
      _runState = PipelineRunState.completed;
      _lastCompletedOutputName = outputName;
    } else {
      _runState = PipelineRunState.idle;
    }
    notifyListeners();
  }

  /// Menyalin file `.bag` dari lokasi mana pun di host ke `pipeline/rosbags/`
  Future<String?> uploadRawRosbag(String sourcePath) async {
    final sourceFile = File(sourcePath);
    if (!await sourceFile.exists()) {
      _lastError = 'File tidak ditemukan: $sourcePath';
      notifyListeners();
      return null;
    }

    final rosbagsDir = Directory(resolveRosbagsDir());
    if (!await rosbagsDir.exists()) {
      await rosbagsDir.create(recursive: true);
    }

    final filename = baseName(sourcePath);
    final destPath = joinPath(rosbagsDir.path, filename);

    // Jika file sudah ada di lokasi yang sama, langsung kembalikan
    final srcAbs = sourceFile.absolute.path;
    final dstAbs = File(destPath).absolute.path;
    if (Platform.isWindows
        ? srcAbs.toLowerCase() == dstAbs.toLowerCase()
        : srcAbs == dstAbs) {
      return filename;
    }

    _isUploading = true;
    _uploadProgress = 0.0;
    _lastError = '';
    notifyListeners();

    try {
      final totalBytes = await sourceFile.length();
      final destFile = File(destPath);
      final sink = destFile.openWrite();
      int copied = 0;

      await for (final chunk in sourceFile.openRead()) {
        sink.add(chunk);
        copied += chunk.length;
        if (totalBytes > 0) {
          final nextProgress = (copied / totalBytes).clamp(0.0, 1.0);
          if ((nextProgress - _uploadProgress).abs() >= 0.02 ||
              nextProgress >= 1.0) {
            _uploadProgress = nextProgress;
            notifyListeners();
          }
        }
      }
      await sink.flush();
      await sink.close();

      _isUploading = false;
      _uploadProgress = 1.0;
      notifyListeners();
      return filename;
    } catch (e) {
      _isUploading = false;
      _uploadProgress = 0.0;
      _lastError = 'Gagal menyalin file rosbag: $e';
      notifyListeners();
      return null;
    }
  }

  /// Menjalankan pipeline Fase 1 sampai 9 untuk file `.bag` tertentu
  Future<bool> startPipeline({
    required String bagFilename,
    bool fast3 = true,
    bool force = false,
    String? fromPhase,
  }) async {
    if (isRunning) {
      _lastError = 'Pipeline sedang berjalan';
      notifyListeners();
      return false;
    }

    if (!_envChecked) {
      await detectEnvironment();
    }

    final pipelineDir = resolvePipelineDir();
    final bagPath = joinPath(resolveRosbagsDir(), bagFilename);
    if (!await File(bagPath).exists()) {
      _lastError = 'File rosbag tidak ditemukan di pipeline/rosbags/$bagFilename';
      _runState = PipelineRunState.failed;
      notifyListeners();
      return false;
    }

    final outName = outputFolderNameForBag(bagFilename);
    final outDirPath = joinPath(resolveOutputsDir(), outName);
    await Directory(outDirPath).create(recursive: true);

    final backend = effectiveBackend;
    if (backend == PipelineBackend.dockerGpu && !_hasDockerImage) {
      _lastError =
          'Docker image "$dockerImageName" belum di-build. Jalankan docker-compose build terlebih dahulu atau pilih Local Venv.';
      _runState = PipelineRunState.failed;
      notifyListeners();
      return false;
    }

    // Hentikan playback yang sedang aktif agar tidak berebut RAM/GPU dengan pipeline
    final player = RosbagPlayerService();
    if (player.isPlaying) {
      await player.stop();
    }

    // Reset state
    _selectedBag = bagFilename;
    _targetOutputName = outName;
    _failedPhaseId = null;
    _currentPhaseId = null;
    _lastError = '';
    _cancelRequested = false;
    _logs.clear();
    _elapsedSeconds = 0;
    _currentPhaseElapsedSeconds = 0;

    // Reset fase yang akan dijalankan
    if (force || fromPhase == null) {
      for (final p in _phases) {
        p.reset();
      }
    } else {
      bool reachedFrom = false;
      for (final p in _phases) {
        if (p.id == fromPhase) reachedFrom = true;
        if (reachedFrom) {
          p.reset();
        }
      }
    }

    // Susun argumen run_pipeline.py
    final scriptArgs = <String>[
      'run_pipeline.py',
      '--bag',
      backend == PipelineBackend.dockerGpu
          ? 'rosbags/$bagFilename'
          : bagPath,
      '--out',
      backend == PipelineBackend.dockerGpu
          ? 'outputs/$outName'
          : outDirPath,
      '--json-events',
    ];
    if (fast3) scriptArgs.add('--fast3');
    if (force) scriptArgs.add('--force');
    if (fromPhase != null && fromPhase.isNotEmpty) {
      scriptArgs.addAll(['--from', fromPhase]);
    }
    // Optimasi hemat RAM/VRAM otomatis di Jetson (unified memory)
    if (_isJetson) {
      scriptArgs.addAll([
        '--isolate-phases',
        '--workers',
        '2',
        '--io-threads',
        '2',
      ]);
    }

    String executable;
    List<String> args;
    Map<String, String> env = {
      ...Platform.environment,
      'PYTHONUNBUFFERED': '1',
      'PYTHONIOENCODING': 'utf-8',
      'HF_HOME': joinPath(pipelineDir, '.cache/huggingface'),
      'YOLO_CONFIG_DIR': joinPath(pipelineDir, '.cache/ultralytics'),
      if (_isJetson) ...{
        'PYTORCH_CUDA_ALLOC_CONF': 'max_split_size_mb:64',
        'OMP_NUM_THREADS': '2',
        'OPENBLAS_NUM_THREADS': '2',
        'MKL_NUM_THREADS': '2',
      },
    };

    if (backend == PipelineBackend.dockerGpu) {
      executable = 'docker';
      args = [
        'run',
        '--rm',
        '--name',
        _dockerRunContainerName,
        if (_isJetson) '--runtime=nvidia' else ...['--gpus', 'all'],
        '--network=host',
        '--shm-size=4gb',
        '-e',
        'PYTHONUNBUFFERED=1',
        '-e',
        'HF_HOME=/workspace/pipeline/.cache/huggingface',
        '-e',
        'YOLO_CONFIG_DIR=/workspace/pipeline/.cache/ultralytics',
        '-v',
        '$pipelineDir:/workspace/pipeline',
        '-w',
        '/workspace/pipeline',
        dockerImageName,
        ...scriptArgs,
      ];
    } else {
      executable = resolvePythonExecutable(pipelineDir);
      args = ['-u', ...scriptArgs];
    }

    _appendLog(
      '[Dashboard] Memulai pipeline (${backend == PipelineBackend.dockerGpu ? "Docker GPU" : "Local Venv"})...',
    );
    _appendLog('[Dashboard] Command: $executable ${args.join(" ")}');

    try {
      _runState = PipelineRunState.running;
      _runStartedAt = DateTime.now();
      _startElapsedTimer();
      notifyListeners();

      _process = await Process.start(
        executable,
        args,
        workingDirectory: pipelineDir,
        environment: env,
      );

      // Listen stdout
      _process!.stdout
          .transform(utf8.decoder)
          .transform(const LineSplitter())
          .listen(_handleStdoutLine);

      // Listen stderr
      _process!.stderr
          .transform(utf8.decoder)
          .transform(const LineSplitter())
          .listen((line) {
        if (line.trim().isNotEmpty) {
          _appendLog('[STDERR] $line');
          notifyListeners();
        }
      });

      // Wait for process exit in background
      _process!.exitCode.then(_handleProcessExit);
      return true;
    } catch (e) {
      _stopElapsedTimer();
      _runState = PipelineRunState.failed;
      _lastError = 'Gagal menjalankan proses pipeline: $e';
      _appendLog('[ERROR] $_lastError');
      notifyListeners();
      return false;
    }
  }

  /// Menghentikan proses pipeline yang sedang berjalan
  Future<void> stopPipeline() async {
    if (!isRunning && _process == null) return;
    _cancelRequested = true;
    _appendLog('[Dashboard] Menghentikan pipeline...');

    try {
      if (_process != null) {
        if (Platform.isWindows) {
          await Process.run(
            'taskkill',
            ['/PID', '${_process!.pid}', '/T', '/F'],
          );
        }
        _process?.kill(ProcessSignal.sigterm);
      }
      if (effectiveBackend == PipelineBackend.dockerGpu) {
        await Process.run('docker', ['rm', '-f', _dockerRunContainerName]);
      }
    } catch (e) {
      debugPrint('Error stopping pipeline: $e');
    }

    _stopElapsedTimer();
    _process = null;
    _runState = PipelineRunState.cancelled;
    for (final p in _phases) {
      if (p.status == PhaseStatus.running) {
        p.status = PhaseStatus.pending;
      }
    }
    _currentPhaseId = null;
    notifyListeners();
  }

  void _handleStdoutLine(String line) {
    if (line.startsWith(_eventPrefix)) {
      final jsonStr = line.substring(_eventPrefix.length).trim();
      try {
        final ev = jsonDecode(jsonStr) as Map<String, dynamic>;
        _processEvent(ev);
      } catch (e) {
        _appendLog('[EventParseError] $e :: $line');
      }
    } else if (line.trim().isNotEmpty) {
      _appendLog(line);
    }
    notifyListeners();
  }

  void _processEvent(Map<String, dynamic> ev) {
    final type = ev['type'] as String? ?? '';
    switch (type) {
      case 'pipeline_start':
        _appendLog('[Pipeline] Memulai urutan fase: ${ev['todo']}');
        break;

      case 'phase_start':
        final phaseId = ev['phase']?.toString() ?? '';
        _currentPhaseId = phaseId;
        _phaseStartedAt = DateTime.now();
        _currentPhaseElapsedSeconds = 0;
        final phase = _findPhase(phaseId);
        if (phase != null) {
          phase.status = PhaseStatus.running;
          phase.errorMessage = null;
          phase.failedItems = [];
        }
        break;

      case 'phase_done':
        final phaseId = ev['phase']?.toString() ?? '';
        final statusStr = ev['status']?.toString() ?? 'done';
        final phase = _findPhase(phaseId);
        if (phase != null) {
          phase.status =
              statusStr == 'skipped' ? PhaseStatus.skipped : PhaseStatus.done;
          phase.durationSeconds = (ev['duration_s'] as num?)?.toDouble();
          phase.nOk = (ev['n_ok'] as num?)?.toInt() ?? 0;
          phase.nWarn = (ev['n_warn'] as num?)?.toInt() ?? 0;
          phase.nFail = (ev['n_fail'] as num?)?.toInt() ?? 0;
        }
        if (_currentPhaseId == phaseId) {
          _currentPhaseId = null;
        }
        break;

      case 'phase_error':
        final phaseId = ev['phase']?.toString() ?? '';
        final msg = ev['message']?.toString() ?? 'Terjadi kesalahan pada fase';
        final failedItems = (ev['failed_items'] as List?)
                ?.map((e) => e.toString())
                .toList() ??
            [];
        final phase = _findPhase(phaseId);
        if (phase != null) {
          phase.status = PhaseStatus.failed;
          phase.durationSeconds = (ev['duration_s'] as num?)?.toDouble();
          phase.errorMessage = msg;
          phase.failedItems = failedItems;
        }
        _failedPhaseId = phaseId;
        _lastError = 'Fase $phaseId gagal: $msg';
        break;

      case 'pipeline_done':
        final status = ev['status']?.toString() ?? '';
        final totalDt = (ev['total_duration_s'] as num?)?.toDouble();
        if (totalDt != null) _elapsedSeconds = totalDt;
        if (status == 'success') {
          _runState = PipelineRunState.completed;
          _lastCompletedOutputName = _targetOutputName;
          _completionCounter++;
          _appendLog(
            '[Pipeline] SEMUA FASE SELESAI! Output siap diputar: $_targetOutputName',
          );
        } else {
          _runState = PipelineRunState.failed;
          _failedPhaseId = ev['failed_phase']?.toString() ?? _failedPhaseId;
        }
        _currentPhaseId = null;
        break;
    }
  }

  void _handleProcessExit(int exitCode) {
    _stopElapsedTimer();
    _process = null;

    if (_cancelRequested) {
      _runState = PipelineRunState.cancelled;
      _appendLog('[Dashboard] Pipeline dibatalkan oleh pengguna.');
    } else if (exitCode == 0) {
      if (_runState != PipelineRunState.completed) {
        _runState = PipelineRunState.completed;
        _lastCompletedOutputName = _targetOutputName;
        _completionCounter++;
      }
    } else {
      _runState = PipelineRunState.failed;
      if (_lastError.isEmpty) {
        _lastError = 'Proses berhenti dengan exit code $exitCode';
      }
      if (_currentPhaseId != null) {
        final phase = _findPhase(_currentPhaseId!);
        if (phase != null && phase.status == PhaseStatus.running) {
          phase.status = PhaseStatus.failed;
          phase.errorMessage ??= _lastError;
          _failedPhaseId = phase.id;
        }
      }
      _appendLog('[Dashboard] Pipeline berhenti dengan error (exit $exitCode).');
    }

    _currentPhaseId = null;
    notifyListeners();
  }

  PipelinePhaseInfo? _findPhase(String id) {
    for (final p in _phases) {
      if (p.id == id) return p;
    }
    return null;
  }

  void _appendLog(String line) {
    _logs.add(line);
    if (_logs.length > _maxLogLines) {
      _logs.removeRange(0, _logs.length - _maxLogLines);
    }
  }

  void clearLogs() {
    _logs.clear();
    notifyListeners();
  }

  void _startElapsedTimer() {
    _elapsedTimer?.cancel();
    _elapsedTimer = Timer.periodic(const Duration(seconds: 1), (_) {
      if (_runStartedAt != null) {
        _elapsedSeconds =
            DateTime.now().difference(_runStartedAt!).inMilliseconds / 1000.0;
      }
      if (_phaseStartedAt != null && _currentPhaseId != null) {
        _currentPhaseElapsedSeconds =
            DateTime.now().difference(_phaseStartedAt!).inMilliseconds / 1000.0;
      }
      notifyListeners();
    });
  }

  void _stopElapsedTimer() {
    _elapsedTimer?.cancel();
    _elapsedTimer = null;
  }

  @override
  void dispose() {
    _stopElapsedTimer();
    _process?.kill();
    super.dispose();
  }
}

