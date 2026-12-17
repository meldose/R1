"""Checks for modules g1_dashboard_v4.py needs that are missing from this checkout.

g1_dashboard_v4.py imports ``voice_input`` at module level and ``vision_backends`` /
``codex_chat`` lazily.  In this repository checkout voice_input.py and vision_backends.py do
not exist and codex_chat.py (untracked) lacks register_settings / codex_models / vision_answer,
so V4 itself does not start here.  IWIS must not hide that:

* voice_input missing  -> a stand-in module is registered that reports "voice input
  unavailable" (status / transcribe raise a clear error, no HTTPS port).  The browser's own
  speech recognition in the chat still works where the browser offers it on http://localhost.
* codex_chat incomplete -> V4's register_model_settings is guarded so the AttributeError does
  not stop the startup; the Codex model settings are then absent.
* vision_backends missing -> nothing to patch (V4 imports it lazily and handles ImportError
  in the settings list); the object detector switch of /sort reports the error when used.

Every substitution is listed in ``BLOCKERS`` and shown in the IWIS process panel.
"""
from __future__ import annotations

import importlib.util
import sys
import types
from typing import Any

BLOCKERS: list[str] = []


def _missing(name: str) -> bool:
    return name not in sys.modules and importlib.util.find_spec(name) is None


def ensure_voice_input() -> None:
    if not _missing("voice_input"):
        return
    BLOCKERS.append("voice_input.py is missing in this checkout: server-side speech recognition (robot Whisper / OpenAI) "
                    "and the HTTPS port are unavailable; browser speech may still work")
    mod = types.ModuleType("voice_input")
    mod.__doc__ = "IWIS stand-in: the real voice_input.py is not in this checkout."
    mod.ASR_MODEL = "gpt-4o-mini-transcribe"
    mod.IWIS_STANDIN = True

    def status(_args: Any = None) -> dict[str, Any]:
        return {"ok": False, "https_port": None, "message": "voice_input.py is not installed in this checkout"}

    def transcribe(_body: Any) -> dict[str, Any]:
        raise ValueError("server-side speech recognition is unavailable: voice_input.py is missing in this checkout")

    mod.status = status
    mod.transcribe = transcribe
    mod.start_https = lambda _handler, _args: None
    mod.preload_local = lambda: None
    sys.modules["voice_input"] = mod


def note_optional_modules() -> None:
    if _missing("vision_backends"):
        BLOCKERS.append("vision_backends.py is missing in this checkout: the /sort detector switch (YOLO / OpenAI / Ollama) and "
                        "the Ollama chat vision fallback do not work")
    try:
        import codex_chat  # noqa: F401
    except Exception as exc:
        BLOCKERS.append(f"codex_chat.py cannot be imported ({type(exc).__name__}): the chat uses the OpenAI chat or the local parser")
        return
    missing = [n for n in ("register_settings", "codex_models") if not hasattr(codex_chat, n)]
    if not hasattr(getattr(codex_chat, "CodexChat", object), "vision_answer"):
        missing.append("CodexChat.vision_answer")
    if missing:
        BLOCKERS.append(f"codex_chat.py in this checkout lacks {', '.join(missing)} (older than g1_dashboard_v4.py): no Codex model "
                        "settings; chat vision falls back to OpenAI / Ollama")


def guard_v4(v4: Any) -> None:
    """V4's register_model_settings only catches ImportError; an incomplete codex_chat raises AttributeError."""
    original = v4.register_model_settings

    def register_model_settings() -> None:
        try:
            original()
        except AttributeError as exc:
            BLOCKERS.append(f"V4 model settings partly registered: {exc}")
            # Register the non-Codex fields V4 would have added after the failing call.
            try:
                import codex_chat
                saved = getattr(codex_chat, "register_settings", None)
                codex_chat.register_settings = lambda *_a, **_k: None
                codex_chat.codex_models = getattr(codex_chat, "codex_models", lambda: [])
                try:
                    original()
                finally:
                    if saved is None:
                        del codex_chat.register_settings
            except Exception:
                pass

    v4.register_model_settings = register_model_settings
