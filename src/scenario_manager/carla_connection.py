import carla


class CarlaConnection:
    """
    CARLA 서버 연결을 담당한다.

    팀원 수정 후보:
    - timeout 처리
    - 서버 재접속
    - map 변경
    """

    def __init__(self, host="127.0.0.1", port=2000, timeout=10.0):
        self.host = host
        self.port = port
        self.timeout = timeout

        self.client = None
        self.world = None

    def connect(self):
        self.client = carla.Client(self.host, self.port)
        self.client.set_timeout(self.timeout)

        self.world = self.client.get_world()
        # A fresh CARLA client can report frame=0 and actors=0 until its first
        # streamed snapshot arrives. Observe passively; the bridge owns ticks.
        self.world.wait_for_tick(self.timeout)

        return self.world

    def print_status(self):
        if self.client is None or self.world is None:
            raise RuntimeError("CARLA server is not connected.")

        print("===== CARLA CONNECTION =====")
        print("Client Version :", self.client.get_client_version())
        print("Server Version :", self.client.get_server_version())
        print("Map            :", self.world.get_map().name)
        print("World ID       :", self.world.id)
        print("Frame          :", self.world.get_snapshot().frame)
        print("Actors         :", len(self.world.get_actors()))
