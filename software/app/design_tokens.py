"""Shared instrument palette and Qt style rules."""
from dataclasses import dataclass

from qfluentwidgets import isDarkTheme, setCustomStyleSheet


@dataclass(frozen=True)
class Tokens:
    canvas: str
    surface: str
    control: str
    border: str
    ink: str
    muted: str
    hover: str
    selected: str
    accent: str
    danger: str
    active: str
    pause: str
    warning: str
    card_radius: int = 8
    radius: int = 6
    height: int = 32
    field_width: int = 292


LIGHT = Tokens("#e9eff5", "#ffffff", "#f2f6fa", "#cbd6e1", "#203246",
               "#8494a6", "#e2ecf6", "#d4e9ff", "#1165b6", "#b72739",
               "#007453", "#995200", "#ac5500")
DARK = Tokens("#0e141c", "#1b2531", "#111a24", "#354454", "#dae6f3",
              "#738599", "#2c3b4e", "#223f5e", "#74baff", "#bf3347",
              "#087c5e", "#a35a09", "#ffc269")


def current():
    return DARK if isDarkTheme() else LIGHT


def rules(t, role):
    if role == "number":
        return 'QLabel { font-family: "Consolas"; font-size: 14px; }'
    if role == "field":
        return (f"QLineEdit, QPushButton {{ background: {t.control}; color: {t.ink}; "
                f"border: 1px solid {t.border}; border-radius: {t.radius}px; }}"
                f"QLineEdit:focus, QPushButton:hover {{ border-color: {t.accent}; }}"
                f"QLineEdit:disabled, QPushButton:disabled {{ color: {t.muted}; }}")
    selector = "QPushButton" if role in ("danger", "active") else "QToolButton"
    color = {"danger": t.danger, "active": t.active, "start": t.active,
             "pause": t.pause}.get(role)
    return (f"{selector} {{ background: {color or t.control}; "
            f"color: {'white' if color else t.ink}; border-radius: {t.radius}px; "
            f"border: 1px solid {color or t.border}; }}"
            f"{selector}:hover {{ background: {color or t.hover}; "
            f"border-color: {'white' if color else t.accent}; }}"
            f"{selector}:checked {{ background: {t.selected}; border-left: 3px solid {t.accent}; }}"
            f"{selector}:pressed {{ border: 2px solid {t.ink}; }}"
            f"{selector}:disabled {{ background: {t.control}; color: {t.muted}; "
            f"border: 1px solid {t.border}; }}")


def style(widget, role):
    setCustomStyleSheet(widget, rules(LIGHT, role), rules(DARK, role))
