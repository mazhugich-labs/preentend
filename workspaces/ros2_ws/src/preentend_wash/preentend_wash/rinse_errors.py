"""Operator messages for the boundaries of the rinse cycle."""


class RinseError(RuntimeError):
    def __init__(self, detail, explanation):
        super().__init__(detail)
        self.explanation = explanation


def explain(error, stage):
    if isinstance(error, RinseError):
        return error.explanation
    detail = str(error)
    if detail.startswith(("Нет ответа от ", "Unavailable service ")):
        return "MoveIt не ответил. Проверьте, что планировщик запущен."
    if detail.startswith("Timeout waiting for"):
        return "Превышено время ожидания Gazebo или контроллеров. Проверьте, что симуляция запущена."
    if stage == "planning":
        return f"Расчёт остановлен. {detail}"
    return f"Движение прервано. Подробности в журнале. {detail}"
