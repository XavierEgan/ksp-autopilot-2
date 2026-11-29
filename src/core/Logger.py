class Logger:
    name: str

    def __init__(self, name: str) -> None:
        self.name = name

    def _log(self, level: str, message: str) -> None:
        print(f"[{level}] {self.name}: {message}")

    def debug(self, message: str) -> None:
        self._log("DEBUG", message)

    def info(self, message: str) -> None:
        self._log("INFO", message)

    def warning(self, message: str) -> None:
        self._log("WARNING", message)

    def error(self, message: str) -> None:
        self._log("ERROR", message)
