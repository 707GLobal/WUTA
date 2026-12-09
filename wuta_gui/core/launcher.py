"""仿真启动模块 - 复用 start_simulator.sh，支持参数配置加载"""

import json
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Optional, Dict, Any

from PyQt5.QtCore import QObject
from PyQt5.QtCore import pyqtSignal

from wuta_gui.core import modes, workspace


class Launcher(QObject):
    """
    仿真启动器 - 调用 start_simulator.sh 启动仿真
    
    信号：
        process_started: (PID)
        process_finished: (exit_code)
        log_line: (level, message)
    """
    
    process_started = pyqtSignal(int)
    process_finished = pyqtSignal(int)
    
    STATE_FILE = ".wuta_gui_state.json"
    
    def __init__(self, wuta_root: str, parent=None):
        super().__init__(parent)
        self.wuta_root = Path(wuta_root)
        self.state_file = self.wuta_root / self.STATE_FILE
        self.process: Optional[subprocess.Popen] = None
        self.log_file: Optional[str] = None
        self._command_text = ""
        self._started_at = ""
        self.last_error = ""
        self.bootstrap_log_file = None
        self._stop_requested = False

    def launch(self, params: Dict[str, Any]) -> bool:
        """
        启动仿真

        Args:
            params: 启动参数字典（mission_mode/track_file/launch_rviz/auto_start）

        Returns:
            是否成功启动
        """
        cmd = self._build_command(params)

        # GUI 日志写入 WUTA_RUN_DIR/sim_modules/gui.log，运行目录由启动脚本输出。
        self.last_error = ""
        self._stop_requested = False
        self._command_text = " ".join(cmd)
        self._started_at = datetime.now().isoformat()

        try:
            log_dir = self.wuta_root / "logs" / "gui"
            log_dir.mkdir(parents=True, exist_ok=True)
            self.bootstrap_log_file = str(
                log_dir / f"launch_{datetime.now():%Y%m%d_%H%M%S_%f}.log")
            self.log_file = self.bootstrap_log_file
            self.process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                cwd=str(self.wuta_root),
                text=True,
                bufsize=1,
                preexec_fn=os.setsid  # 创建新进程组
            )

            # 保存状态
            state = {
                "pid": self.process.pid,
                "cmd": cmd,
                "log_file": self.log_file,
                "started_at": self._started_at,
                "params": params,
                "status": "running"
            }
            self._save_state(state)

            # 启动日志读取线程
            self.log_thread = threading.Thread(target=self._read_logs, daemon=True)
            self.process_started.emit(self.process.pid)
            self.log_thread.start()

            return True

        except Exception as e:
            self.last_error = str(e)
            print(f"启动失败: {e}", file=sys.stderr)
            return False
    
    def _build_command(self, params: Dict[str, Any]) -> list:
        """构建启动命令"""
        start_script = workspace.find_start_script(self.wuta_root)
        cmd = ["bash", str(start_script)]

        # 跳过构建（启动页面已确保构建完成）
        cmd.append("--skip-build")

        # 添加 launch 参数
        launch_args = self._params_to_args(params)
        cmd.extend(launch_args)

        return cmd
    
    def _params_to_args(self, params: Dict[str, Any]) -> list:
        """将参数字典转换为 launch 参数列表"""
        args = []

        # 基础参数
        if 'mission_mode' in params:
            mode = params['mission_mode']
            mode_name = modes.MODE_LAUNCH.get(mode, "trackdrive") if isinstance(mode, int) else mode
            args.append(f"mission_mode:={mode_name}")
        
        if 'track_file' in params:
            track_val = params['track_file']
            if track_val and track_val != "default":
                # 提取文件名（不含路径和扩展名）
                track_val = Path(track_val).stem
            args.append(f"track_file:={track_val}")
        
        algorithm = params.get('controller_algorithm', 'mpc')
        if algorithm not in ('mpc', 'pure_pursuit'):
            raise ValueError(f"Unknown controller algorithm: {algorithm}")
        args.append(f"controller_algorithm:={algorithm}")

        # 定位模式
        localization = params.get('localization_mode', 'ekf')
        args.append(f"use_ground_truth_localization:={'true' if localization == 'truth' else 'false'}")
        
        # 布尔选项
        bool_params = {
            'launch_rviz': 'launch_rviz',
            'auto_start': 'auto_start',
            'launch_ins': 'launch_ins',
            'launch_localization': 'launch_localization',
        }
        
        for param_key, launch_key in bool_params.items():
            if param_key in params:
                value = params[param_key]
                args.append(f"{launch_key}:={'true' if value else 'false'}")
        
        # 数值参数
        numeric_params = [
            'startup_delay'
        ]
        
        for param in numeric_params:
            if param in params:
                args.append(f"{param}:={params[param]}")
        
        return args
    
    def _read_logs(self):
        """读取日志输出，并在拿到运行目录后写入 gui.log"""
        if not self.process:
            return

        log_handle = None
        tail = deque(maxlen=20)
        bootstrap = open(self.bootstrap_log_file, "a", encoding="utf-8")
        bootstrap.write(f"# Command: {self._command_text}\n# Started: {self._started_at}\n\n")
        try:
            for line in iter(self.process.stdout.readline, ''):
                if not line:
                    continue
                stripped = line.strip()
                bootstrap.write(line)
                bootstrap.flush()
                if stripped:
                    tail.append(stripped)

                if log_handle is None:
                    if stripped.startswith("WUTA_RUN_DIR="):
                        run_dir = Path(stripped.split("=", 1)[1].strip())
                        target = run_dir / "sim_modules" / "gui.log"
                        try:
                            target.parent.mkdir(parents=True, exist_ok=True)
                            log_handle = open(target, "a", encoding="utf-8")
                            log_handle.write(f"# Command: {self._command_text}\n")
                            log_handle.write(f"# Started: {self._started_at}\n\n")
                            log_handle.flush()
                            self.log_file = str(target)
                            state = self._load_state()
                            if state:
                                state["log_file"] = self.log_file
                                self._save_state(state)
                        except OSError:
                            log_handle = None
                else:
                    log_handle.write(stripped + "\n")
                    log_handle.flush()
        finally:
            bootstrap.close()
            if log_handle:
                log_handle.close()

        # 在运行目录生成前退出的错误也必须显示并保存。
        self.process.wait()
        if self.process.returncode != 0 and not self._stop_requested:
            self.last_error = "\n".join(tail)
        state = self._load_state()
        if state:
            state.update(status="stopped", exit_code=self.process.returncode)
            self._save_state(state)
        self.process_finished.emit(self.process.returncode)
    
    def stop(self):
        """停止仿真"""
        self._stop_requested = True
        if self.process and self.process.poll() is None:
            try:
                # 发送 SIGTERM 到进程组
                os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)

                # 等待 2 秒
                time.sleep(2)

                # 如果还在运行，强制终止
                if self.process.poll() is None:
                    os.killpg(os.getpgid(self.process.pid), signal.SIGKILL)

            except (ProcessLookupError, OSError):
                pass

        # 兜底：清理脱离进程组而残留的模拟器节点
        # （killpg 只覆盖 start_simulator.sh 的进程组，嵌套 launch 的
        #   节点如 ins_simulator 可能处于独立会话，必须按命令匹配清理）
        self._cleanup_leftovers()

        # 更新状态
        state = self._load_state()
        if state:
            state["status"] = "stopped"
            self._save_state(state)

    def _cleanup_leftovers(self):
        """清理仿真残留进程与 launch 临时文件（幂等，失败静默）"""
        patterns = [
            str(self.wuta_root / "WUTA-SIM" / "install"),
            "simulator.launch.py",
        ]
        try:
            for pattern in patterns:
                subprocess.run(
                    ["pkill", "-TERM", "-f", pattern],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            time.sleep(1.5)
            for pattern in patterns:
                subprocess.run(
                    ["pkill", "-KILL", "-f", pattern],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            # 清理 launch 生成的临时参数文件
            import glob
            for path in glob.glob("/tmp/launch_params_*"):
                try:
                    os.remove(path)
                except OSError:
                    pass
        except Exception:
            pass
    
    def is_running(self) -> bool:
        """检查仿真是否正在运行"""
        return self.process is not None and self.process.poll() is None
    
    def get_log_file(self) -> Optional[str]:
        """获取日志文件路径"""
        return self.log_file
    
    def get_status(self) -> Dict[str, Any]:
        """获取当前状态"""
        state = self._load_state()
        if not state:
            return {"status": "idle"}
        
        pid = state.get("pid")
        if pid and self._is_process_running(pid):
            state["status"] = "running"
        else:
            state["status"] = "stopped"
        
        return state
    
    def _is_process_running(self, pid: int) -> bool:
        """检查进程是否运行"""
        try:
            os.kill(pid, 0)
            return True
        except (OSError, ProcessLookupError):
            return False
    
    def _save_state(self, state: Dict[str, Any]):
        """保存状态到文件"""
        try:
            with open(self.state_file, 'w') as f:
                json.dump(state, f, indent=2, ensure_ascii=False)
        except Exception:
            pass
    
    def _load_state(self) -> Optional[Dict[str, Any]]:
        """加载状态"""
        try:
            if self.state_file.exists():
                with open(self.state_file) as f:
                    return json.load(f)
        except Exception:
            pass
        return None
