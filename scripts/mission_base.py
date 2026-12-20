#!/usr/bin/env python3
"""
mission_base.py
───────────────
Classe base limpa e direta para todas as rotinas de missão do TurtleBot 4.
Executa navegação via Nav2 (/navigate_to_pose) exatamente como no RViz!
"""
import math
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

_WAYPOINT_NAMES = [
    "dock_station",
    "predock_point",
    "delivery_red",
    "delivery_blue",
    "failure_zone",
    "failure_pickup",
    "pickup_point",
    "inventory_point",
    "supply_point",
]


@dataclass
class Waypoint:
    x: float
    y: float
    yaw: float  # radianos


def yaw_to_quat_z_w(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def receipt_is_fresh(received_at: Optional[float], now: float, max_age_s: float) -> bool:
    """Retorna True somente para uma medição recebida dentro da janela informada."""
    return received_at is not None and 0.0 <= now - received_at <= max_age_s


RETURN_TIMEOUT_S = 240.0
DOCK_TIMEOUT_S = 45.0  # um dock normal leva uns 25 s
DOCK_CANCEL_WAIT_S = 10.0
DOCK_CLEARANCE_M = 0.26  # raio do robô (0,19) e mais 7 cm
DOCK_IGNORE_M = 0.40  # a estação e a parede dela ficam perto de propósito
DOCK_STRAY_M = 0.80  # o predock fica a 0,43 m da estação


def dock_danger(scan, base, laser, station) -> Optional[str]:
    """Avalia uma leitura do laser durante o dock.

    base: (x, y, yaw) do robô no mapa. laser: (x, y, yaw) do sensor no robô.
    """
    bx, by, byaw = base
    stray = math.hypot(bx - station[0], by - station[1])
    if stray > DOCK_STRAY_M:
        return f"o robô se afastou {stray:.2f} m da base"
    cos, sin = math.cos(byaw), math.sin(byaw)
    near = 0
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min < distance < 1.0:
            continue
        angle = scan.angle_min + index * scan.angle_increment + laser[2]
        x, y = laser[0] + distance * math.cos(angle), laser[1] + distance * math.sin(angle)
        if math.hypot(x, y) >= DOCK_CLEARANCE_M:
            continue
        mx, my = bx + cos * x - sin * y, by + sin * x + cos * y
        if math.hypot(mx - station[0], my - station[1]) > DOCK_IGNORE_M:
            near += 1
    return "há um objeto encostando no robô" if near >= 3 else None


class MissionBase(Node):
    _dock_busy = False
    _dock_run = 0  # muda a cada dock; um resultado atrasado não vale para o seguinte
    _dock_cancel_requested = False
    _dock_goal_handle = None
    _dock_guard_timer = None
    _last_scan = None
    _nav_run = 0

    def __init__(self, node_name: str = "mission_base"):
        super().__init__(node_name)

        # ── Parâmetros ──────────────────────────────────────
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("dock_tries", 2)
        self.declare_parameter("dock_status_max_age_s", 3.0)
        self.declare_parameter("post_undock_stabilize_s", 8.0)
        self.declare_parameter("nav_input_max_age_s", 3.0)
        self.declare_parameter("nav_input_wait_timeout_s", 25.0)
        self.declare_parameter("nav_input_stable_samples", 5)

        for name in _WAYPOINT_NAMES:
            self.declare_parameter(name, [0.0, 0.0, 0.0])

        self.frame_id: str = self.get_parameter("frame_id").get_parameter_value().string_value
        self.base_frame_id: str = self.get_parameter("base_frame_id").get_parameter_value().string_value
        self.dock_tries: int = int(self.get_parameter("dock_tries").value)
        self.dock_status_max_age_s = float(
            self.get_parameter("dock_status_max_age_s").value
        )
        self.post_undock_stabilize_s = float(self.get_parameter("post_undock_stabilize_s").value)
        self.nav_input_max_age_s = float(self.get_parameter("nav_input_max_age_s").value)
        self.nav_input_wait_timeout_s = float(self.get_parameter("nav_input_wait_timeout_s").value)
        self.nav_input_stable_samples = int(self.get_parameter("nav_input_stable_samples").value)
        self._validate_configuration()

        self.waypoints: Dict[str, Waypoint] = {
            name: self._wp_from_param(name) for name in _WAYPOINT_NAMES
        }

        self._cb_group = ReentrantCallbackGroup()
        self._is_docked: Optional[bool] = None
        self._last_dock_status_monotonic: Optional[float] = None
        self.create_subscription(DockStatus, "/dock_status", self._on_dock_status, 10, callback_group=self._cb_group)

        self._last_scan_monotonic: Optional[float] = None
        self._last_odom_monotonic: Optional[float] = None
        self._scan_subscription = None
        self._odom_subscription = None
        self._tf_buffer = None
        self._tf_listener = None

        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_unstamped", 10)
        self._current_goal_handle = None
        self._is_cancelling = False
        self._is_user_cancelled = False
        self._auto_dock_recovering = False
        self._finish_started = False
        self._completion_notified = False
        self._nav_wait_timer = None
        self._nav_wait_done_cb = None
        self._nav_wait_stable_count = 0
        self._nav_not_before_monotonic = 0.0
        self._nav_retry_timer = None

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose", callback_group=self._cb_group)
        self.dock_client = ActionClient(self, Dock, "/dock", callback_group=self._cb_group)
        self.undock_client = ActionClient(self, Undock, "/undock", callback_group=self._cb_group)
        self._clear_global_client = self.create_client(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap",
            callback_group=self._cb_group,
        )
        self._clear_local_client = self.create_client(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap",
            callback_group=self._cb_group,
        )
        # Quando a Create 3 entra na dock ela deixa de publicar o TF
        # odom->base_link e o RPLidar pode parar. Manter os costmaps ativos
        # nesse estado faz o Nav2 repetir consultas TF impossíveis e crescer o
        # log sem limite. PAUSE preserva o processo e sua geração; RESUME é
        # feito logo após o undock, antes de qualquer meta de navegação.
        self._nav_lifecycle_client = self.create_client(
            ManageLifecycleNodes,
            "/lifecycle_manager_navigation/manage_nodes",
            callback_group=self._cb_group,
        )

    def _validate_configuration(self) -> None:
        positive_values = {
            "dock_tries": self.dock_tries,
            "dock_status_max_age_s": self.dock_status_max_age_s,
            "post_undock_stabilize_s": self.post_undock_stabilize_s,
            "nav_input_max_age_s": self.nav_input_max_age_s,
            "nav_input_wait_timeout_s": self.nav_input_wait_timeout_s,
            "nav_input_stable_samples": self.nav_input_stable_samples,
        }
        invalid = [name for name, value in positive_values.items() if value <= 0]
        if invalid:
            raise ValueError(f"Parâmetros devem ser maiores que zero: {', '.join(invalid)}")

    def _on_dock_status(self, msg: DockStatus):
        self._is_docked = bool(msg.is_docked)
        self._last_dock_status_monotonic = time.monotonic()
        if msg.is_docked and self._dock_cancel_requested:
            self._dock_busy = False  # na base não há manobra em curso, mesmo que a resposta tenha se perdido

    def _on_scan(self, msg: LaserScan) -> None:
        self._last_scan = msg
        self._last_scan_monotonic = time.monotonic()

    def _on_odom(self, _msg: Odometry) -> None:
        self._last_odom_monotonic = time.monotonic()

    def _start_navigation_observers(self) -> None:
        if self._scan_subscription is not None:
            return
        self._last_scan_monotonic = None
        self._last_odom_monotonic = None
        self._scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self._odom_subscription = self.create_subscription(
            Odometry,
            "/odom",
            self._on_odom,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self._tf_buffer = Buffer(node=self)
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
            spin_thread=False,
        )

    def _stop_navigation_observers(self) -> None:
        """Reseta medições sem destruir entidades dentro de callbacks.

        O MultiThreadedExecutor pode estar montando sua wait-set enquanto o
        callback de conclusão roda. Desregistrar o TransformListener ou
        destruir subscriptions nesse ponto deixa event handlers marcados para
        destruição ainda referenciados pela wait-set e derruba o processo com
        ``InvalidHandle``. Os observadores são pequenos e podem permanecer no
        nó; a missão seguinte exige amostras novas porque os timestamps são
        zerados aqui.
        """
        self._last_scan_monotonic = None
        self._last_odom_monotonic = None

    def _wp_from_param(self, name: str) -> Waypoint:
        v = self.get_parameter(name).value
        if not isinstance(v, (list, tuple)) or len(v) != 3:
            raise ValueError(f"Waypoint '{name}' deve conter exatamente [x, y, yaw]")
        if not all(math.isfinite(float(item)) for item in v):
            raise ValueError(f"Waypoint '{name}' contém valor não finito")
        return Waypoint(float(v[0]), float(v[1]), float(v[2]))

    def begin_mission(self, on_complete=None, watchdog_timeout_s: float = 180.0) -> None:
        """Inicializa o estado compartilhado de uma nova missão."""
        self._on_complete = on_complete
        self._finish_started = False
        self._completion_notified = False
        self._is_cancelling = False
        self._is_user_cancelled = False
        self._auto_dock_recovering = False
        self._cancel_navigation_wait()
        self._cancel_navigation_retry()
        self._start_navigation_observers()
        self.start_mission_watchdog(watchdog_timeout_s)

    def start_mission_watchdog(self, timeout_sec: float = 180.0) -> None:
        """Inicia temporizador de segurança para cancelar a missão se ela ultrapassar timeout_sec."""
        self.stop_mission_watchdog()

        def _on_watchdog_timeout():
            self.get_logger().warn(f"⚠️ Watchdog de missão atingiu o timeout de {timeout_sec}s!")
            self.finish_mission(False, "Mission watchdog timeout")

        self._watchdog_timer = self.create_timer(
            timeout_sec,
            _on_watchdog_timeout,
            callback_group=self._cb_group,
        )

    def stop_mission_watchdog(self) -> None:
        """Cancela o watchdog sem destruir sua entidade durante callback."""
        if hasattr(self, "_watchdog_timer") and self._watchdog_timer is not None:
            try:
                self._watchdog_timer.cancel()
            except Exception:
                pass
            self._watchdog_timer = None

    def clear_costmaps(self) -> bool:
        """Solicita limpeza dos costmaps pelos clientes ROS do próprio nó."""
        dispatched = True
        for label, client in (
            ("global", self._clear_global_client),
            ("local", self._clear_local_client),
        ):
            if not client.wait_for_service(timeout_sec=0.0):
                self.get_logger().warn(f"Serviço de limpeza do costmap {label} indisponível")
                dispatched = False
                continue
            try:
                future = client.call_async(ClearEntireCostmap.Request())
                future.add_done_callback(
                    lambda fut, costmap=label: self._on_costmap_clear_result(fut, costmap)
                )
            except Exception as exc:
                self.get_logger().error(f"Falha ao solicitar limpeza do costmap {label}: {exc}")
                dispatched = False
        return dispatched

    def _on_costmap_clear_result(self, future, label: str) -> None:
        try:
            future.result()
            self.get_logger().info(f"Costmap {label} limpo com confirmação do serviço")
        except Exception as exc:
            self.get_logger().error(f"Serviço de limpeza do costmap {label} falhou: {exc}")

    def cancel_current_mission(self):
        """Cancela a meta corrente e para no local, sem iniciar novo movimento."""
        self.get_logger().warn("⚠️ Solicitado cancelamento de missão em andamento...")
        self._is_cancelling = True
        self._is_user_cancelled = True
        self.stop_mission_watchdog()
        self._cancel_navigation_wait()
        self._cancel_navigation_retry()

        stop_msg = Twist()
        for _ in range(5):
            self._cmd_vel_pub.publish(stop_msg)

        self._dock_run += 1  # o resultado do dock cancelado não pode repetir a manobra
        self._stop_dock_guard()
        if self._dock_busy:
            self._request_dock_cancel()
            if self._finish_started:  # parada durante o recolhimento automático
                self._auto_dock_recovering = False
                self._notify_mission_complete(False)

        goal_handle = self._current_goal_handle
        if goal_handle is None:
            self.finish_mission(False, "Missão cancelada pelo usuário; nenhuma meta Nav2 ativa.")
            return

        try:
            cancel_future = goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self._on_cancel_response)
        except Exception as exc:
            self.get_logger().error(f"Falha ao solicitar cancelamento da meta: {exc}")
            self.finish_mission(False, "Cancelamento solicitado, mas a confirmação da meta falhou.")

    def _on_cancel_response(self, future) -> None:
        try:
            response = future.result()
            confirmed = bool(getattr(response, "goals_canceling", []))
            if confirmed:
                message = "Cancelamento da meta confirmado; robô mantido no local."
            else:
                message = "Servidor não confirmou meta em cancelamento; robô mantido no local."
        except Exception as exc:
            message = f"Falha ao confirmar cancelamento da meta: {exc}"
        self.finish_mission(False, message)

    def _navigation_inputs_status(self) -> tuple[bool, str]:
        now = time.monotonic()
        if now < self._nav_not_before_monotonic:
            remaining = self._nav_not_before_monotonic - now
            return False, f"estabilização pós-undock ({remaining:.1f}s restantes)"
        if not receipt_is_fresh(self._last_scan_monotonic, now, self.nav_input_max_age_s):
            return False, "/scan ausente ou antigo"
        if not receipt_is_fresh(self._last_odom_monotonic, now, self.nav_input_max_age_s):
            return False, "/odom ausente ou antigo"
        try:
            if self._tf_buffer is None:
                return False, "observador TF não inicializado"
            transform = self._tf_buffer.lookup_transform(
                self.frame_id,
                self.base_frame_id,
                Time(),
            )
            tf_stamp = Time.from_msg(transform.header.stamp)
            tf_age_s = (self.get_clock().now() - tf_stamp).nanoseconds / 1e9
            if tf_age_s < -0.5 or tf_age_s > self.nav_input_max_age_s:
                return False, f"TF {self.frame_id}->{self.base_frame_id} antiga ({tf_age_s:.2f}s)"
        except (TransformException, ValueError, RuntimeError) as exc:
            return False, f"TF {self.frame_id}->{self.base_frame_id} indisponível ({exc})"
        return True, "scan, odom e TF frescos"

    def _wait_for_navigation_inputs(self, done_cb: Callable[[bool], None]) -> None:
        self._cancel_navigation_wait()
        self._nav_wait_done_cb = done_cb
        self._nav_wait_stable_count = 0
        start = time.monotonic()
        deadline = max(start, self._nav_not_before_monotonic) + self.nav_input_wait_timeout_s
        last_reason = {"value": "ainda não medido"}

        def _check() -> None:
            if self._is_cancelling or (
                self._finish_started and not self._auto_dock_recovering
            ):
                self._complete_navigation_wait(False)
                return
            ready, reason = self._navigation_inputs_status()
            last_reason["value"] = reason
            self._nav_wait_stable_count = self._nav_wait_stable_count + 1 if ready else 0
            if self._nav_wait_stable_count >= self.nav_input_stable_samples:
                self.get_logger().info(
                    f"Entradas de navegação confirmadas por {self.nav_input_stable_samples} amostras: {reason}"
                )
                self._complete_navigation_wait(True)
            elif time.monotonic() >= deadline:
                self.get_logger().error(
                    f"Timeout aguardando entradas de navegação: {last_reason['value']}"
                )
                self._complete_navigation_wait(False)

        self._nav_wait_timer = self.create_timer(0.2, _check, callback_group=self._cb_group)

    def _complete_navigation_wait(self, ready: bool) -> None:
        callback = self._nav_wait_done_cb
        self._nav_wait_done_cb = None
        self._cancel_navigation_wait()
        if callback is not None:
            callback(ready)

    def _cancel_navigation_wait(self) -> None:
        timer = getattr(self, "_nav_wait_timer", None)
        self._nav_wait_timer = None
        self._nav_wait_done_cb = None
        if timer is not None:
            try:
                timer.cancel()
            except Exception:
                pass

    def _schedule_navigation_retry(
        self,
        wp_name: str,
        done_cb: Callable[[bool], None],
        retry_count: int,
    ) -> None:
        self._cancel_navigation_retry()

        def _retry() -> None:
            self._cancel_navigation_retry()
            if self._is_cancelling or (
                self._finish_started and not self._auto_dock_recovering
            ):
                done_cb(False)
                return
            self.navigate_to(wp_name, done_cb, retry_count)

        self._nav_retry_timer = self.create_timer(
            1.5,
            _retry,
            callback_group=self._cb_group,
        )

    def _cancel_navigation_retry(self) -> None:
        timer = getattr(self, "_nav_retry_timer", None)
        self._nav_retry_timer = None
        if timer is not None:
            try:
                timer.cancel()
            except Exception:
                pass

    def navigate_to(self, wp_name: str, done_cb: Callable[[bool], None], retry_count: int = 0) -> None:
        """Envia goal de navegação para o waypoint `wp_name` diretamente via Nav2 com retentativas automáticas."""
        if self._is_cancelling:
            done_cb(False)
            return

        if wp_name not in self.waypoints:
            self.get_logger().error(f"Waypoint desconhecido: {wp_name}")
            done_cb(False)
            return

        self.get_logger().info(f"Validando entradas de navegação antes do goal '{wp_name}'...")
        self._wait_for_navigation_inputs(
            lambda ready: self._send_navigation_goal(wp_name, done_cb, retry_count)
            if ready
            else done_cb(False)
        )

    def _send_navigation_goal(
        self,
        wp_name: str,
        done_cb: Callable[[bool], None],
        retry_count: int = 0,
    ) -> None:
        if self._is_cancelling or (
            self._finish_started and not self._auto_dock_recovering
        ):
            done_cb(False)
            return

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Servidor Nav2 (/navigate_to_pose) indisponível!")
            done_cb(False)
            return

        wp = self.waypoints[wp_name]
        qz, qw = yaw_to_quat_z_w(wp.yaw)

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame_id
        goal.pose.pose.position.x = wp.x
        goal.pose.pose.position.y = wp.y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        attempt_str = f" (Tentativa {retry_count + 1}/3)" if retry_count > 0 else ""
        self.get_logger().info(f"🚀 Enviando Goal Nav2 para '{wp_name}': x={wp.x:.3f}, y={wp.y:.3f}{attempt_str}")

        self._nav_run += 1
        run = self._nav_run
        future = self.nav_client.send_goal_async(goal)

        def _on_sent(fut):
            try:
                gh = fut.result()
                self._current_goal_handle = gh
                if not gh.accepted:
                    self.get_logger().error(f"Goal Nav2 rejeitado para waypoint '{wp_name}'")
                    self._current_goal_handle = None
                    if retry_count < 2 and not self._is_cancelling:
                        self.get_logger().warn(f"⚠️ Reenviando goal para '{wp_name}' em 1.5s após rejeição...")
                        self.clear_costmaps()
                        self._schedule_navigation_retry(
                            wp_name, done_cb, retry_count + 1
                        )
                    else:
                        done_cb(False)
                    return

                self.get_logger().info(f"✅ Goal Nav2 aceito! Navegando para '{wp_name}'...")
                gh.get_result_async().add_done_callback(
                    lambda rf: self._on_nav_result(rf, wp_name, done_cb, retry_count)
                    if run == self._nav_run else None
                )
            except Exception as e:
                self.get_logger().error(f"Exceção ao enviar goal Nav2 ({e})")
                done_cb(False)

        future.add_done_callback(_on_sent)

    def _on_nav_result(self, fut, wp_name: str, done_cb: Callable[[bool], None], retry_count: int = 0):
        self._current_goal_handle = None
        try:
            status = fut.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f"📍 Chegou ao waypoint '{wp_name}' com SUCESSO!")
                done_cb(True)
            elif status == GoalStatus.STATUS_CANCELED or getattr(self, "_is_user_cancelled", False) or getattr(self, "_is_cancelling", False):
                self.get_logger().warn(f"🛑 Navegação para '{wp_name}' interrompida por cancelamento.")
                done_cb(False)
            else:
                self.get_logger().error(f"❌ Nav2 falhou para '{wp_name}' — status={status}")
                if retry_count < 2 and not getattr(self, "_is_user_cancelled", False) and not getattr(self, "_is_cancelling", False):
                    self.get_logger().warn(f"⚠️ Retentando navegação para '{wp_name}' (Tentativa {retry_count + 2}/3)...")
                    self.clear_costmaps()
                    self._schedule_navigation_retry(
                        wp_name, done_cb, retry_count + 1
                    )
                else:
                    done_cb(False)
        except Exception as e:
            self.get_logger().error(f"Exceção no resultado do Nav2 ({e})")
            done_cb(False)

    def undock(self, done_cb: Callable[[bool], None]) -> None:
        """Executa undock físico se o robô estiver na dock."""
        now = time.monotonic()
        if not receipt_is_fresh(
            self._last_dock_status_monotonic,
            now,
            self.dock_status_max_age_s,
        ):
            self.get_logger().error(
                "Estado da dock ausente ou antigo em /dock_status; undock recusado"
            )
            done_cb(False)
            return

        if self._is_docked is False:
            self.get_logger().info("Robô já undockado — garantindo Nav2 ativo antes da missão")
            self._resume_nav2_after_undock(done_cb)
            return

        if not self.undock_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("/undock indisponível; missão não continuará")
            done_cb(False)
            return

        try:
            future = self.undock_client.send_goal_async(Undock.Goal())

            def _on_sent(fut):
                try:
                    gh = fut.result()
                    if not gh.accepted:
                        self.get_logger().error("Undock rejeitado; missão não continuará")
                        done_cb(False)
                        return
                    def _on_undock_result(rf):
                        try:
                            status = rf.result().status
                        except Exception as exc:
                            self.get_logger().error(f"Falha ao ler resultado do undock: {exc}")
                            done_cb(False)
                            return
                        if status != GoalStatus.STATUS_SUCCEEDED:
                            self.get_logger().error(f"Undock falhou — status={status}")
                            done_cb(False)
                            return
                        self._is_docked = False
                        self._last_dock_status_monotonic = time.monotonic()
                        self._nav_not_before_monotonic = (
                            self._last_dock_status_monotonic
                            + self.post_undock_stabilize_s
                        )
                        self.get_logger().info(
                            "Undock confirmado; aguardando estabilização e dados frescos antes do próximo goal"
                        )
                        self._resume_nav2_after_undock(done_cb)

                    gh.get_result_async().add_done_callback(_on_undock_result)
                except Exception as exc:
                    self.get_logger().error(f"Falha ao enviar goal de undock: {exc}")
                    done_cb(False)

            future.add_done_callback(_on_sent)
        except Exception as exc:
            self.get_logger().error(f"Exceção ao iniciar undock: {exc}")
            done_cb(False)

    def _resume_nav2_after_undock(self, done_cb: Callable[[bool], None]) -> None:
        """Retoma a mesma geração Nav2, se ela foi pausada na dock.

        Se o servidor de ação já está disponível, o Nav2 nunca foi pausado e
        não se envia um RESUME redundante. Nenhuma meta é enviada aqui.
        """
        if self.nav_client.wait_for_server(timeout_sec=0.2):
            self.clear_costmaps()
            done_cb(True)
            return
        if not self._nav_lifecycle_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error(
                "Nav2 está indisponível e /lifecycle_manager_navigation/manage_nodes não respondeu"
            )
            done_cb(False)
            return
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.RESUME
        future = self._nav_lifecycle_client.call_async(request)

        def _on_resume(result_future):
            try:
                response = result_future.result()
                if response.success is not True:
                    self.get_logger().error("Nav2 recusou RESUME após undock")
                    done_cb(False)
                    return
                if not self.nav_client.wait_for_server(timeout_sec=5.0):
                    self.get_logger().error("Nav2 confirmou RESUME, mas /navigate_to_pose não reapareceu")
                    done_cb(False)
                    return
                self.get_logger().info("Nav2 retomado na mesma geração após undock")
                self.clear_costmaps()
                done_cb(True)
            except Exception as exc:
                self.get_logger().error(f"Falha ao retomar Nav2 após undock: {exc}")
                done_cb(False)

        future.add_done_callback(_on_resume)

    def _pause_nav2_after_dock(self, done_cb: Callable[[], None]) -> None:
        """Pausa Nav2 depois do dock sem encerrar a geração em execução."""
        if not self._nav_lifecycle_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error(
                "Dock físico confirmado, mas não foi possível pausar Nav2: serviço lifecycle ausente"
            )
            done_cb()
            return
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.PAUSE
        future = self._nav_lifecycle_client.call_async(request)

        def _on_pause(result_future):
            try:
                response = result_future.result()
                if response.success is True:
                    self.get_logger().info(
                        "Nav2 pausado na dock; processo preservado e pronto para RESUME no próximo undock"
                    )
                else:
                    self.get_logger().error("Dock físico confirmado, mas Nav2 recusou PAUSE")
            except Exception as exc:
                self.get_logger().error(f"Dock físico confirmado, mas PAUSE do Nav2 falhou: {exc}")
            done_cb()

        future.add_done_callback(_on_pause)

    def dock(self, done_cb: Callable[[bool], None], tries_left: Optional[int] = None) -> None:
        """Executa dock físico na estação de recarga, vigiado pelo laser."""
        if tries_left is None:
            tries_left = self.dock_tries

        # Uma missão já encerrada pelo operador não pode voltar a mover o robô.
        if self._is_cancelling or (
            self._finish_started and not self._auto_dock_recovering
        ):
            done_cb(False)
            return

        # Um segundo pedido com o primeiro em curso derruba o create3_republisher
        # do robô, e toda a telemetria da base vai junto.
        if self._dock_busy:
            self.get_logger().error("Já existe um docking em andamento; novo pedido não enviado")
            done_cb(False)
            return

        if not self.dock_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("/dock indisponível")
            done_cb(False)
            return

        self.get_logger().info(f"Iniciando Docking... ({tries_left} tentativa(s))")
        self._dock_run += 1
        run = self._dock_run
        self._dock_busy = True
        self._dock_cancel_requested = False
        self._dock_goal_handle = None

        def _ended(docked: bool) -> None:
            self._dock_goal_handle = None
            self._dock_busy = False
            if run != self._dock_run:  # abandonado: quem cancelou decide o que vem depois
                return
            self._dock_run += 1
            self._stop_dock_guard()
            if docked:
                self._is_docked = True
                self._last_dock_status_monotonic = time.monotonic()
                self.get_logger().info("✅ Docking concluído com SUCESSO!")
                self._pause_nav2_after_dock(lambda: done_cb(True))
            elif tries_left > 1:
                self.get_logger().warn("Docking não concluído; voltando ao predock_point antes de repetir")
                self.navigate_to(
                    "predock_point",
                    lambda ok: self.dock(done_cb, tries_left - 1) if ok else done_cb(False),
                )
            else:
                done_cb(False)

        def _on_result(fut) -> None:
            try:
                _ended(fut.result().status == GoalStatus.STATUS_SUCCEEDED)
            except Exception as exc:
                self.get_logger().error(f"Falha ao ler resultado do docking: {exc}")
                _ended(False)

        def _on_sent(fut) -> None:
            try:
                gh = fut.result()
                if not gh.accepted:
                    self.get_logger().warn("Dock rejeitado")
                    _ended(False)
                    return
                self._dock_goal_handle = gh
                gh.get_result_async().add_done_callback(_on_result)
                if self._dock_cancel_requested:
                    gh.cancel_goal_async()
            except Exception as exc:
                self.get_logger().error(f"Falha ao enviar docking: {exc}")
                _ended(False)

        try:
            self._start_dock_guard(run, done_cb)
            self.dock_client.send_goal_async(Dock.Goal()).add_done_callback(_on_sent)
        except Exception as exc:
            self.get_logger().error(f"Exceção ao iniciar docking: {exc}")
            _ended(False)

    def _request_dock_cancel(self) -> None:
        """Pede o cancelamento; o fim só é confirmado pelo resultado da action."""
        if not self._dock_busy or self._dock_cancel_requested:
            return
        self._dock_cancel_requested = True
        if self._dock_goal_handle is not None:
            self._dock_goal_handle.cancel_goal_async()

    def _start_dock_guard(self, run: int, done_cb: Callable[[bool], None]) -> None:
        """Durante o dock quem dirige é a Create 3, que não lê o laser: vigia por ela."""
        started = time.monotonic()
        seen = {"scan": None, "bad": 0, "cancelled_at": None}

        def _check() -> None:
            if run != self._dock_run:
                return
            now = time.monotonic()
            if seen["cancelled_at"] is not None:
                if now - seen["cancelled_at"] > DOCK_CANCEL_WAIT_S:
                    self._dock_run += 1
                    self._stop_dock_guard()
                    self.get_logger().error("A base não confirmou o fim do docking; nenhum outro pedido será enviado")
                    done_cb(False)
                return
            reason = None
            if now - started > DOCK_TIMEOUT_S:
                reason = f"não encaixou em {DOCK_TIMEOUT_S:.0f} s"
            elif (
                self._is_docked is not True
                and self._last_scan is not None
                and self._last_scan is not seen["scan"]
                and receipt_is_fresh(self._last_scan_monotonic, now, 1.0)
            ):
                seen["scan"] = self._last_scan
                danger = self._dock_danger(self._last_scan)
                seen["bad"] = seen["bad"] + 1 if danger else 0
                if seen["bad"] >= 3:
                    reason = danger
            if reason:
                self.get_logger().warn(f"Docking interrompido: {reason}")
                seen["cancelled_at"] = now
                self._request_dock_cancel()

        self._stop_dock_guard()
        self._dock_guard_timer = self.create_timer(0.1, _check, callback_group=self._cb_group)

    def _stop_dock_guard(self) -> None:
        timer, self._dock_guard_timer = self._dock_guard_timer, None
        if timer is not None:
            try:
                timer.cancel()
            except Exception:
                pass

    def _dock_danger(self, scan: LaserScan) -> Optional[str]:
        """Motivo para interromper o dock, ou None. Sem TF não há como julgar."""
        try:
            base = self._planar_tf(self.frame_id, self.base_frame_id)
            laser = self._planar_tf(self.base_frame_id, scan.header.frame_id)
        except (TransformException, AttributeError, ValueError, RuntimeError):
            return None
        station = self.waypoints["dock_station"]
        return dock_danger(scan, base, laser, (station.x, station.y))

    def _planar_tf(self, target: str, source: str) -> tuple[float, float, float]:
        transform = self._tf_buffer.lookup_transform(target, source, Time()).transform
        q = transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return transform.translation.x, transform.translation.y, yaw

    def _abandon_dock(self, next_cb: Callable[[bool], None]) -> None:
        """Encerra o dock em curso sem chamar seu callback; next_cb(True) quando a base confirmar."""
        self._dock_run += 1
        self._stop_dock_guard()
        self._request_dock_cancel()
        deadline = time.monotonic() + DOCK_CANCEL_WAIT_S
        holder = {}

        def _check() -> None:
            if holder.get("done") or (self._dock_busy and time.monotonic() < deadline):
                return
            holder["done"] = True
            holder["timer"].cancel()
            next_cb(not self._dock_busy)

        holder["timer"] = self.create_timer(0.2, _check, callback_group=self._cb_group)

    def return_to_dock(self, done_cb: Callable[[bool], None]) -> None:
        """Navega para predock_point e em seguida acopla na Dock Station."""
        self.get_logger().info("Navegando para predock_point para iniciar o Docking...")
        # A tarefa já terminou: a volta tem prazo próprio. Antes, o prazo da
        # missão estourava no meio do dock e disparava um segundo dock.
        if getattr(self, "_watchdog_timer", None) is not None:
            self.start_mission_watchdog(RETURN_TIMEOUT_S)
        self.navigate_to(
            "predock_point",
            lambda ok: self.dock(done_cb) if ok else done_cb(False),
        )

    def finish_mission(self, success: bool, msg: str = ""):
        """Finaliza a missão e notifica o mission_manager."""
        if self._finish_started:
            return
        self._finish_started = True
        self.stop_mission_watchdog()
        self._cancel_navigation_wait()
        self._cancel_navigation_retry()
        if msg:
            if success:
                self.get_logger().info(msg)
            else:
                self.get_logger().error(msg)

        if getattr(self, "_is_user_cancelled", False):
            self._is_user_cancelled = False
            self._is_cancelling = False
            self._notify_mission_complete(False)
            return

        if not success and self._is_docked is False and not getattr(self, "_auto_dock_recovering", False):
            self._auto_dock_recovering = True
            self.get_logger().warn("🔋 BATERIA SAFEGUARD: Missão falhou enquanto undockado! Recolhendo robô para a Dock Station...")

            def _on_emergency_dock_done(dock_ok: bool):
                self._auto_dock_recovering = False
                self._notify_mission_complete(False)

            self._nav_run += 1  # a meta antiga, se houver, não deve mais ser repetida
            if not self._dock_busy:
                self.return_to_dock(_on_emergency_dock_done)
                return

            def _after_cancel(ended: bool):
                if ended:
                    self.return_to_dock(_on_emergency_dock_done)
                else:
                    self.get_logger().error("A base não confirmou o fim do docking; recolha o robô manualmente")
                    _on_emergency_dock_done(False)

            self._abandon_dock(_after_cancel)
            return

        self._notify_mission_complete(success)

    def _notify_mission_complete(self, success: bool) -> None:
        if self._completion_notified:
            return
        self._completion_notified = True
        self._stop_navigation_observers()
        if hasattr(self, "_on_complete") and self._on_complete:
            self._on_complete(success)
