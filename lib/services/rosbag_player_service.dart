import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'package:flutter/foundation.dart';
import 'ros_service.dart';
import 'rosbag_pipeline_service.dart';

/// Service to control rosbag playback via Docker container or direct pipeline stream
class RosbagPlayerService extends ChangeNotifier {
  static final RosbagPlayerService _instance = RosbagPlayerService._internal();
  factory RosbagPlayerService() => _instance;
  RosbagPlayerService._internal();

  // Playback state
  bool _isPlaying = false;
  bool get isPlaying => _isPlaying;

  bool _isLoading = false;
  bool get isLoading => _isLoading;

  String _currentFile = '';
  String get currentFile => _currentFile;

  String _statusMessage = '';
  String get statusMessage => _statusMessage;

  String _lastError = '';
  String get lastError => _lastError;

  // Process reference for stopping
  Process? _playProcess;

  // Docker container name
  static const String _containerName = 'veptron-rosbag-player';

  // Rosbag directories
  static const String _containerRosbagDir = '/rosbags';
  static const String _containerTempDir = '/tmp/uploaded_rosbags';

  /// Check if Docker container is running
  Future<bool> isContainerRunning() async {
    try {
      final result = await Process.run('docker', [
        'ps',
        '--filter',
        'name=$_containerName',
        '--filter',
        'status=running',
        '-q',
      ]);
      return result.stdout.toString().trim().isNotEmpty;
    } catch (e) {
      debugPrint('Error checking container: $e');
      return false;
    }
  }

  /// Check if rosbag or stream is currently playing
  Future<bool> isRosbagPlaying() async {
    if (_playProcess != null) return true;
    try {
      if (!Platform.isWindows) {
        final pgrepStream =
            await Process.run('pgrep', ['-f', 'fase10_stream.py']);
        if (pgrepStream.exitCode == 0 &&
            pgrepStream.stdout.toString().trim().isNotEmpty) {
          return true;
        }
      }
      final result = await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        'pgrep -f "rosbag play"',
      ]);
      return result.exitCode == 0;
    } catch (e) {
      return false;
    }
  }

  /// Force stop all rosbag and stream processes
  Future<void> forceStopAll() async {
    try {
      if (_playProcess != null) {
        if (Platform.isWindows) {
          try {
            await Process.run(
              'taskkill',
              ['/PID', '${_playProcess!.pid}', '/T', '/F'],
            );
          } catch (_) {}
        }
        _playProcess!.kill(ProcessSignal.sigterm);
        _playProcess = null;
      }
      if (Platform.isWindows) {
        try {
          await Process.run('powershell', [
            '-NoProfile',
            '-Command',
            r"Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*fase10_stream.py*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }",
          ]);
        } catch (_) {}
      } else {
        try {
          await Process.run('pkill', ['-f', 'fase10_stream.py']);
        } catch (_) {}
      }
      try {
        await Process.run('docker', ['rm', '-f', 'veptron-rosbag-stream']);
      } catch (_) {}
      try {
        await Process.run('docker', [
          'exec',
          _containerName,
          'bash',
          '-c',
          'pkill -f "rosbag play" || true',
        ]);
        await Process.run(
          'docker-compose',
          ['-f', _dockerComposeFile, 'stop', 'rosbag-player'],
          workingDirectory: _dockerComposeDir,
        );
      } catch (_) {}

      _isPlaying = false;
      _currentFile = '';
      _statusMessage = 'Playback stopped';
      RosService().setStreamingActive(false);
      notifyListeners();
      debugPrint('🛑 Force stopped all rosbag and stream processes');
    } catch (e) {
      debugPrint('Error force stopping rosbag: $e');
    }
  }

  /// Cleanup on app shutdown
  Future<void> cleanup() async {
    debugPrint('🧹 Cleaning up RosbagPlayerService...');
    await forceStopAll();
  }

  /// Ensure temp directory exists in container
  Future<void> _ensureTempDirExists() async {
    try {
      await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        'mkdir -p $_containerTempDir && chmod 777 $_containerTempDir',
      ]);
    } catch (e) {
      debugPrint('Error creating temp dir: $e');
    }
  }

  /// Initialize service and check existing rosbag status
  Future<void> initialize() async {
    debugPrint('🎬 Initializing RosbagPlayerService...');
    final isPlaying = await isRosbagPlaying();
    if (isPlaying) {
      debugPrint('⚠️ Rosbag or stream already playing - stopping...');
      await forceStopAll();
    }
    await _ensureTempDirExists();
    debugPrint('✅ RosbagPlayerService initialized');
  }

  // Path to docker-compose file (dynamically resolved)
  static String get _dockerComposeDir {
    final exeDir = File(Platform.resolvedExecutable).parent;
    final candidates = <String>[
      RosbagPipelineService.joinPath(Directory.current.path, 'deployment'),
      RosbagPipelineService.joinPath(exeDir.path, 'deployment'),
    ];
    var cur = exeDir;
    for (int i = 0; i < 6; i++) {
      final parent = cur.parent;
      if (parent.path == cur.path) break;
      candidates.add(RosbagPipelineService.joinPath(parent.path, 'deployment'));
      cur = parent;
    }
    candidates.addAll([
      '/home/mevi/dashboard-veptron/deployment',
      'deployment',
    ]);
    for (final p in candidates) {
      if (Directory(p).existsSync()) return Directory(p).absolute.path;
    }
    return RosbagPipelineService.joinPath(Directory.current.path, 'deployment');
  }
  static const String _dockerComposeFile = 'docker-compose.rosbag.yml';

  /// Start Docker container using docker-compose
  Future<bool> _startContainer({
    required String rosbagFile,
    bool loop = true,
    double rate = 1.0,
  }) async {
    try {
      debugPrint('🐳 Starting Docker container with rosbag: $rosbagFile');
      _statusMessage = 'Starting Docker container...';
      notifyListeners();

      // Use docker-compose to start container with environment variables
      final result = await Process.run(
        'docker-compose',
        ['-f', _dockerComposeFile, 'up', '-d', 'rosbag-player'],
        workingDirectory: _dockerComposeDir,
        environment: {
          ...Platform.environment,
          'ROSBAG_FILE': rosbagFile,
          'LOOP': loop.toString(),
          'RATE': rate.toString(),
        },
      );

      if (result.exitCode == 0) {
        debugPrint('✅ Docker container started');
        // Wait for container to be ready
        await Future.delayed(const Duration(seconds: 2));
        return true;
      } else {
        debugPrint('❌ Failed to start container: ${result.stderr}');
        _lastError = result.stderr.toString();
        return false;
      }
    } catch (e) {
      debugPrint('❌ Error starting container: $e');
      _lastError = e.toString();
      return false;
    }
  }

  /// Restart Docker container with new rosbag file
  Future<bool> _restartContainerWithRosbag({
    required String rosbagFile,
    bool loop = true,
    double rate = 1.0,
  }) async {
    try {
      debugPrint('🔄 Restarting container with new rosbag: $rosbagFile');
      _statusMessage = 'Restarting with new rosbag...';
      notifyListeners();

      // Stop existing container
      await Process.run(
        'docker-compose',
        ['-f', _dockerComposeFile, 'stop', 'rosbag-player'],
        workingDirectory: _dockerComposeDir,
      );

      // Remove container to apply new environment
      await Process.run(
        'docker-compose',
        ['-f', _dockerComposeFile, 'rm', '-f', 'rosbag-player'],
        workingDirectory: _dockerComposeDir,
      );

      // Start with new environment
      return await _startContainer(
        rosbagFile: rosbagFile,
        loop: loop,
        rate: rate,
      );
    } catch (e) {
      debugPrint('❌ Error restarting container: $e');
      _lastError = e.toString();
      return false;
    }
  }

  /// Start rosbag playback or direct pipeline stream
  Future<bool> play({
    required String rosbagFile,
    bool loop = false,
    double rate = 1.0,
  }) async {
    _isLoading = true;
    _lastError = '';
    _statusMessage = 'Starting playback...';
    notifyListeners();

    try {
      // 1. Force stop all existing processes first
      await forceStopAll();

      final filename = RosbagPipelineService.baseName(rosbagFile);

      // 2. Check if this is a processed pipeline output directory inside dashboard-veptron/pipeline/outputs
      final pipelineDir = Directory(RosbagPipelineService.resolvePipelineDir());
      final outputsDir = Directory(RosbagPipelineService.resolveOutputsDir());
      final fase10File = File(
        RosbagPipelineService.joinPath(pipelineDir.path, 'fase10_stream.py'),
      );

      Directory? targetOutputDir;
      final directOutputDir = Directory(
        RosbagPipelineService.joinPath(outputsDir.path, filename),
      );
      if (await directOutputDir.exists()) {
        targetOutputDir = directOutputDir;
      } else if (filename.toLowerCase().endsWith('.bag')) {
        // Jika user memilih .bag yang sudah punya hasil proses di pipeline/outputs/
        final mappedName =
            RosbagPipelineService.outputFolderNameForBag(filename);
        final mappedDir = Directory(
          RosbagPipelineService.joinPath(outputsDir.path, mappedName),
        );
        if (await Directory(
                  RosbagPipelineService.joinPath(
                    mappedDir.path,
                    'fase5_payload',
                  ),
                ).exists() ||
            await Directory(
                  RosbagPipelineService.joinPath(
                    mappedDir.path,
                    'fase9_road_scene',
                  ),
                ).exists()) {
          targetOutputDir = mappedDir;
        }
      }

      if (await pipelineDir.exists() &&
          await fase10File.exists() &&
          targetOutputDir != null) {
        final outFolderAbs = targetOutputDir.absolute.path;
        final outFolderName =
            RosbagPipelineService.baseName(targetOutputDir.path);

        final pipelineSvc = RosbagPipelineService();
        if (!pipelineSvc.envChecked) {
          await pipelineSvc.detectEnvironment();
        }

        final useDocker =
            pipelineSvc.effectiveBackend == PipelineBackend.dockerGpu &&
                pipelineSvc.hasDockerImage;

        String executable;
        List<String> args;
        if (useDocker) {
          executable = 'docker';
          args = [
            'run',
            '--rm',
            '--name',
            'veptron-rosbag-stream',
            '--network=host',
            '-v',
            '${pipelineDir.path}:/workspace/pipeline',
            '-w',
            '/workspace/pipeline',
            RosbagPipelineService.dockerImageName,
            'fase10_stream.py',
            '--out',
            'outputs/$outFolderName',
            '--speed',
            rate.toString(),
            if (loop) '--loop',
          ];
        } else {
          executable =
              RosbagPipelineService.resolvePythonExecutable(pipelineDir.path);
          args = [
            '-u',
            'fase10_stream.py',
            '--out',
            outFolderAbs,
            '--speed',
            rate.toString(),
            if (loop) '--loop',
          ];
        }

        debugPrint(
          '🚀 Launching pipeline stream: $executable ${args.join(" ")}',
        );
        _playProcess = await Process.start(
          executable,
          args,
          workingDirectory: pipelineDir.path,
          environment: {
            ...Platform.environment,
            'PYTHONUNBUFFERED': '1',
            'PYTHONIOENCODING': 'utf-8',
          },
          mode: ProcessStartMode.normal,
        );

        // WAJIB drain stdout agar pipe buffer Windows (4 KB) tidak deadlock
        // saat fase10_stream.py mencetak checkpoint & log streaming.
        _playProcess!.stdout
            .transform(utf8.decoder)
            .transform(const LineSplitter())
            .listen((line) {
          if (line.trim().isNotEmpty) {
            debugPrint('📡 [fase10] $line');
          }
        });

        _playProcess!.stderr
            .transform(utf8.decoder)
            .transform(const LineSplitter())
            .listen((line) {
          if (line.trim().isNotEmpty) {
            _lastError = line.trim();
            debugPrint('⚠️ fase10_stream stderr: $line');
          }
        });

        _playProcess!.exitCode.then((exitCode) {
          debugPrint('🏁 Stream process finished (exit: $exitCode)');
          _isPlaying = false;
          _playProcess = null;
          if (exitCode != 0 && _lastError.isEmpty) {
            _lastError = 'fase10_stream keluar dengan kode $exitCode';
          }
          RosService().setStreamingActive(false);
          notifyListeners();
        });

        _isPlaying = true;
        _currentFile = outFolderName;
        _statusMessage =
            'Streaming: $outFolderName (Speed: ${rate}x, Loop: ${loop ? "On" : "Off"})';
        _isLoading = false;
        RosService().setStreamingActive(true);
        notifyListeners();
        return true;
      }

      // 3. Fallback: try Docker container playback
      final containerRunning = await isContainerRunning();
      if (!containerRunning) {
        debugPrint('🐳 Container not running, starting...');
        final started = await _startContainer(
          rosbagFile: filename,
          loop: loop,
          rate: rate,
        );

        if (!started) {
          _lastError = 'Failed to start Docker container: $_lastError';
          _isLoading = false;
          _statusMessage = 'Failed to start container';
          notifyListeners();
          return false;
        }

        _isPlaying = true;
        _currentFile = filename;
        _statusMessage = 'Playing: $filename';
        _isLoading = false;
        RosService().setStreamingActive(true);
        notifyListeners();
        return true;
      }

      // Container is running, restart it with new rosbag
      debugPrint('🔄 Container running, restarting with new rosbag...');
      final restarted = await _restartContainerWithRosbag(
        rosbagFile: filename,
        loop: loop,
        rate: rate,
      );

      if (restarted) {
        _isPlaying = true;
        _currentFile = filename;
        _statusMessage = 'Playing: $filename';
        _isLoading = false;
        RosService().setStreamingActive(true);
        notifyListeners();
        return true;
      } else {
        _lastError = 'Failed to restart container: $_lastError';
        _statusMessage = 'Failed to restart';
        _isLoading = false;
        notifyListeners();
        return false;
      }
    } catch (e) {
      _lastError = e.toString();
      _statusMessage = 'Error: $e';
      _isLoading = false;
      notifyListeners();
      return false;
    }
  }

  /// Stop rosbag playback
  Future<bool> stop() async {
    _isLoading = true;
    _statusMessage = 'Stopping playback...';
    notifyListeners();

    try {
      await forceStopAll();
      _isPlaying = false;
      _currentFile = '';
      _statusMessage = 'Stopped';
      _isLoading = false;
      RosService().setStreamingActive(false);
      notifyListeners();
      return true;
    } catch (e) {
      _lastError = e.toString();
      _isLoading = false;
      notifyListeners();
      return false;
    }
  }

  /// Pause rosbag playback (press space in rosbag)
  Future<bool> pause() async {
    return await stop();
  }

  /// Cek apakah item yang dipilih adalah folder hasil pemrosesan pipeline (siap play)
  bool isProcessedOutput(String name) {
    if (name.isEmpty || name.toLowerCase().endsWith('.bag')) return false;
    final dir = Directory(
      RosbagPipelineService.joinPath(
        RosbagPipelineService.resolveOutputsDir(),
        name,
      ),
    );
    return dir.existsSync();
  }

  /// Daftar HANYA folder output hasil pemrosesan pipeline (siap putar via fase10_stream)
  Future<List<String>> listProcessedOutputs() async {
    return RosbagPipelineService().listProcessedOutputs();
  }

  /// List available rosbag files & processed pipeline outputs from project directories
  Future<List<String>> listRosbagFiles() async {
    final processed = <String>{};
    final rawBags = <String>{};
    try {
      // 1. Scan processed pipeline outputs di dashboard-veptron/pipeline/outputs/
      final outputsDir = Directory(RosbagPipelineService.resolveOutputsDir());
      if (await outputsDir.exists()) {
        final entities = await outputsDir.list().toList();
        for (final ent in entities) {
          if (ent is Directory) {
            final name = RosbagPipelineService.baseName(ent.path);
            final hasScene = await Directory(
              RosbagPipelineService.joinPath(ent.path, 'fase9_road_scene'),
            ).exists();
            final hasPayload = await Directory(
              RosbagPipelineService.joinPath(ent.path, 'fase5_payload'),
            ).exists();
            if (hasScene || hasPayload) {
              processed.add(name);
            }
          }
        }
      }

      // 2. Scan raw .bag files di dashboard-veptron/pipeline/rosbags/ & deployment/rosbags/
      final possibleDirs = [
        RosbagPipelineService.resolveRosbagsDir(),
        RosbagPipelineService.joinPath(_dockerComposeDir, 'rosbags'),
        RosbagPipelineService.joinPath(
          Directory.current.path,
          'deployment/rosbags',
        ),
      ];

      for (final p in possibleDirs) {
        final dir = Directory(p);
        if (await dir.exists()) {
          final files = await dir
              .list()
              .where(
                (entity) =>
                    entity is File && entity.path.toLowerCase().endsWith('.bag'),
              )
              .map((entity) => RosbagPipelineService.baseName(entity.path))
              .toList();

          rawBags.addAll(files);
        }
      }

      // 3. Check Docker container if running
      try {
        final result = await Process.run('docker', [
          'exec',
          _containerName,
          'bash',
          '-c',
          '(ls $_containerRosbagDir/*.bag 2>/dev/null; ls $_containerTempDir/*.bag 2>/dev/null) | xargs -n1 basename | sort -u',
        ]);

        if (result.exitCode == 0) {
          final files = result.stdout
              .toString()
              .trim()
              .split('\n')
              .where((f) => f.isNotEmpty && f.endsWith('.bag'))
              .toList();
          rawBags.addAll(files);
        }
      } catch (_) {}

      final sortedProcessed = processed.toList()..sort();
      final sortedRaw = rawBags.toList()..sort();
      return [...sortedProcessed, ...sortedRaw];
    } catch (e) {
      debugPrint('Error listing rosbags: $e');
      return [];
    }
  }

  /// Get info about a rosbag file
  Future<String> getRosbagInfo(String filename) async {
    try {
      // Try to find the file in both directories
      final checkMounted = await Process.run('docker', [
        'exec',
        _containerName,
        'test',
        '-f',
        '$_containerRosbagDir/$filename',
      ]);

      final checkTemp = await Process.run('docker', [
        'exec',
        _containerName,
        'test',
        '-f',
        '$_containerTempDir/$filename',
      ]);

      String rosbagPath;
      if (checkMounted.exitCode == 0) {
        rosbagPath = '$_containerRosbagDir/$filename';
      } else if (checkTemp.exitCode == 0) {
        rosbagPath = '$_containerTempDir/$filename';
      } else {
        return 'Error: File not found in container';
      }

      final result = await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        'source /opt/ros/noetic/setup.bash && rosbag info $rosbagPath',
      ]);

      if (result.exitCode == 0) {
        return result.stdout.toString();
      }
      return 'Error: ${result.stderr}';
    } catch (e) {
      return 'Error: $e';
    }
  }

  /// Check if a specific rosbag file exists
  Future<bool> rosbagExists(String filename) async {
    final files = await listRosbagFiles();
    return files.contains(filename);
  }

  /// Menyalin file rosbag langsung ke `pipeline/rosbags/` di dalam project
  Future<String?> copyRosbagToProject(String hostPath) async {
    final filename = await RosbagPipelineService().uploadRawRosbag(hostPath);
    if (filename == null) {
      _lastError = RosbagPipelineService().lastError;
    }
    return filename;
  }

  /// Copy rosbag file from host to container
  /// Returns true if successful
  Future<bool> copyRosbagToContainer(String hostPath) async {
    try {
      final file = File(hostPath);
      if (!await file.exists()) {
        _lastError = 'File not found: $hostPath';
        return false;
      }

      final filename = RosbagPipelineService.baseName(hostPath);

      // Ensure temp directory exists
      await _ensureTempDirExists();

      // Copy file to container's temp directory (writable)
      final result = await Process.run('docker', [
        'cp',
        hostPath,
        '$_containerName:$_containerTempDir/$filename',
      ]);

      if (result.exitCode == 0) {
        debugPrint('✅ Copied $filename to container temp directory');
        return true;
      } else {
        _lastError = 'Failed to copy: ${result.stderr}';
        debugPrint('❌ Copy failed: ${result.stderr}');
        return false;
      }
    } catch (e) {
      _lastError = e.toString();
      debugPrint('❌ Error copying file: $e');
      return false;
    }
  }

  /// List files in container's /rosbags directory with details
  /// Returns list of maps with filename, size, and date
  Future<List<Map<String, String>>> listRosbagFilesDetailed() async {
    try {
      final result = await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        '(ls -lh $_containerRosbagDir/*.bag 2>/dev/null; ls -lh $_containerTempDir/*.bag 2>/dev/null) || echo ""',
      ]);

      if (result.exitCode == 0 && result.stdout.toString().trim().isNotEmpty) {
        final lines = result.stdout.toString().trim().split('\n');
        final files = <Map<String, String>>[];

        for (final line in lines) {
          if (line.isEmpty) continue;
          // Parse ls -lh output: permissions user group size month day time filename
          final parts = line.split(RegExp(r'\s+'));
          if (parts.length >= 9) {
            final filename = parts.last.split('/').last;
            final size = parts[4];
            final date = '${parts[5]} ${parts[6]} ${parts[7]}';

            files.add({
              'filename': filename,
              'size': size,
              'date': date,
              'path': parts.last,
            });
          }
        }
        return files;
      }
      return [];
    } catch (e) {
      debugPrint('Error listing detailed rosbags: $e');
      return [];
    }
  }

  /// Execute command inside container and return output
  Future<String> execInContainer(String command) async {
    try {
      final result = await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        command,
      ]);

      if (result.exitCode == 0) {
        return result.stdout.toString();
      } else {
        return 'Error: ${result.stderr}';
      }
    } catch (e) {
      return 'Error: $e';
    }
  }

  /// Browse directories inside container
  Future<List<String>> listContainerDirectory(String path) async {
    try {
      final result = await Process.run('docker', [
        'exec',
        _containerName,
        'bash',
        '-c',
        'ls -1 "$path" 2>/dev/null || echo ""',
      ]);

      if (result.exitCode == 0) {
        return result.stdout
            .toString()
            .trim()
            .split('\n')
            .where((f) => f.isNotEmpty)
            .toList();
      }
      return [];
    } catch (e) {
      debugPrint('Error listing directory: $e');
      return [];
    }
  }

  @override
  void dispose() {
    _playProcess?.kill();
    super.dispose();
  }
}
