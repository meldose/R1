"""Language and vision-language models behind one tiny interface.

Model strings are "<backend>:<model>" or just "<backend>":

    "codex"                       Codex CLI (your `codex login`, ChatGPT plan; no API credits)
    "codex:gpt-5.6-luna"
    "openai:gpt-4.1-mini"         OpenAI API (OPENAI_API_KEY, needs credits)
    "ollama:gemma3:1b"            local Ollama server (no key, slower on the Jetson)
    "ollama:qwen2.5vl:7b"         local vision model
    "auto"                        codex -> openai -> ollama, the first that answers

    llm = LLM("ollama:gemma3:1b", system="You are a friendly robot.")
    llm.reply("Hello!")                      # keeps the conversation
    llm.ask("One-off question", image=jpeg)  # no history; image = JPEG bytes or a BGR array
    llm.reset()
"""
from __future__ import annotations

import base64
import json
import os
import re
import tempfile
from typing import Any, Dict, List, Optional, Union

DEFAULT_SYSTEM = ("You are the voice of a Unitree G1 humanoid robot at the EF Robotics Academy. "
                  "Answer briefly (1-3 sentences) and clearly: your answer is spoken aloud. "
                  "Answer in the language of the question.")
DEFAULTS = {
    "openai": {"chat": os.environ.get("OPENAI_CHAT_MODEL", "gpt-4.1-mini"), "vision": os.environ.get("OPENAI_VISION_MODEL", "gpt-4.1-mini")},
    "ollama": {"chat": os.environ.get("OLLAMA_CHAT_MODEL", "gemma3:1b"), "vision": os.environ.get("OLLAMA_VISION_MODEL", "qwen2.5vl:7b")},
    "codex": {"chat": os.environ.get("G1_CODEX_CHAT_MODEL", "gpt-5.6-luna"), "vision": os.environ.get("G1_CODEX_CHAT_MODEL", "gpt-5.6-luna")},
}
BACKENDS = ("codex", "openai", "ollama")
OLLAMA_HOST = os.environ.get("OLLAMA_HOST", "http://127.0.0.1:11434").rstrip("/")

Image = Union[bytes, Any, None]  # JPEG bytes or a numpy BGR image


def parse_model(spec: Optional[str]) -> tuple:
    """'ollama:gemma3:1b' -> ('ollama', 'gemma3:1b');  'openai' -> ('openai', None);  'gpt-4o' -> ('openai', 'gpt-4o')."""
    spec = (spec or "auto").strip()
    head, _, rest = spec.partition(":")
    if head.lower() in BACKENDS + ("auto",):
        return head.lower(), (rest or None)
    return ("openai", spec) if spec.startswith(("gpt", "o1", "o3", "o4")) else ("ollama", spec)


def to_jpeg(image: Image) -> Optional[bytes]:
    if image is None or isinstance(image, (bytes, bytearray)):
        return None if image is None else bytes(image)
    if hasattr(image, "jpeg") and getattr(image, "jpeg"):  # an RGBDFrame
        return image.jpeg
    import cv2
    arr = getattr(image, "rgb", image)
    ok, buf = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    if not ok:
        raise ValueError("could not encode the image as JPEG")
    return buf.tobytes()


# ---------------------------------------------------------------------------
# backends: each takes OpenAI-style messages [{"role", "content"}] + an optional JPEG
# ---------------------------------------------------------------------------

def _openai(messages: List[Dict[str, str]], model: str, jpeg: Optional[bytes], max_tokens: int) -> str:
    import requests

    key = os.environ.get("OPENAI_API_KEY")
    if not key:
        raise RuntimeError("OPENAI_API_KEY is not set")
    msgs = [dict(m) for m in messages]
    if jpeg is not None:
        url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
        msgs[-1]["content"] = [{"type": "text", "text": msgs[-1]["content"]}, {"type": "image_url", "image_url": {"url": url}}]
    base = os.environ.get("OPENAI_BASE_URL", "https://api.openai.com/v1").rstrip("/")
    r = requests.post(f"{base}/chat/completions", timeout=60, headers={"Authorization": f"Bearer {key}"},
                      json={"model": model, "messages": msgs, "max_tokens": max_tokens})
    if r.status_code != 200:
        raise RuntimeError(f"OpenAI HTTP {r.status_code}: {r.text[:300]}")
    return str(r.json()["choices"][0]["message"]["content"] or "").strip()


def _ollama(messages: List[Dict[str, str]], model: str, jpeg: Optional[bytes], max_tokens: int) -> str:
    import requests

    msgs = [dict(m) for m in messages]
    if jpeg is not None:
        msgs[-1]["images"] = [base64.b64encode(jpeg).decode("ascii")]
    try:
        r = requests.post(f"{OLLAMA_HOST}/api/chat", timeout=300, json={
            "model": model, "messages": msgs, "stream": False, "think": False, "keep_alive": "30m",
            "options": {"num_predict": max_tokens, "temperature": 0.3}})
    except requests.RequestException as exc:
        raise RuntimeError(f"Ollama not reachable at {OLLAMA_HOST} (ollama serve running?): {exc}") from exc
    if r.status_code == 404:
        raise RuntimeError(f"Ollama has no model {model!r}: run `ollama pull {model}`")
    if r.status_code != 200:
        raise RuntimeError(f"Ollama HTTP {r.status_code}: {r.text[:300]}")
    return str((r.json().get("message") or {}).get("content", "")).strip()


class _Codex:
    """One shared `codex app-server` process (academy/codex_chat.py)."""

    server = None

    @classmethod
    def run(cls, messages: List[Dict[str, str]], model: str, jpeg: Optional[bytes], max_tokens: int) -> str:
        import codex_chat  # academy module; on sys.path via _backend

        if not codex_chat.codex_binary():
            raise RuntimeError("the codex CLI is not installed (npm i -g @openai/codex, then codex login)")
        if cls.server is None:
            cls.server = codex_chat.CodexAppServer(log=lambda *_: None)
        system = "\n".join(m["content"] for m in messages if m["role"] == "system")
        convo = [m for m in messages if m["role"] != "system"]
        # The whole conversation goes into one ephemeral turn: simple and stateless on the Codex side.
        history = "\n".join(f"{m['role'].upper()}: {m['content']}" for m in convo[:-1])
        text = (f"Conversation so far:\n{history}\n\n" if history else "") + convo[-1]["content"]
        items: List[Dict[str, Any]] = [{"type": "text", "text": text}]
        tmp = None
        if jpeg is not None:
            codex_chat.WORK_DIR.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(suffix=".jpg", dir=codex_chat.WORK_DIR, delete=False) as fh:
                fh.write(jpeg)
                tmp = fh.name
            items.append({"type": "localImage", "path": tmp})
        try:
            thread = cls.server.start_thread(system + "\nPlain sentences, no markdown.", [], model)
            try:
                return cls.server.run_turn(thread, items, model, "low")
            finally:
                cls.server.drop_thread(thread)
        finally:
            if tmp:
                try:
                    os.unlink(tmp)
                except OSError:
                    pass


_RUN = {"openai": _openai, "ollama": _ollama, "codex": _Codex.run}


class LLM:
    """A chat (or vision) model with a conversation history."""

    def __init__(self, model: str = "auto", system: str = DEFAULT_SYSTEM, kind: str = "chat",
                 max_tokens: int = 300, verbose: bool = False) -> None:
        self.backend, self.model = parse_model(model)
        self.kind = kind                 # "chat" or "vision": picks the default model per backend
        self.system = system
        self.max_tokens = int(max_tokens)
        self.verbose = verbose
        self.history: List[Dict[str, str]] = []
        self.last_backend: Optional[str] = None

    def __repr__(self) -> str:
        return f"<LLM {self.backend}:{self.model or 'default'}>"

    def _order(self) -> List[str]:
        if self.backend != "auto":
            return [self.backend]
        order = ["codex", "openai", "ollama"]
        if not os.environ.get("OPENAI_API_KEY"):
            order.remove("openai")
        return order

    def _complete(self, messages: List[Dict[str, str]], image: Image = None) -> str:
        jpeg = to_jpeg(image)
        errors = []
        for backend in self._order():
            model = self.model if self.backend != "auto" and self.model else DEFAULTS[backend][self.kind if jpeg is None else "vision"]
            try:
                answer = _RUN[backend](messages, model, jpeg, self.max_tokens)
                self.last_backend = f"{backend}:{model}"
                return answer
            except Exception as exc:
                errors.append(f"{backend}: {exc}")
                if self.verbose:
                    print(f"[llm] {errors[-1]}")
        raise RuntimeError("no model answered -- " + " | ".join(errors))

    def reply(self, text: str, image: Image = None) -> str:
        """One conversation turn (history is kept; see reset())."""
        messages = [{"role": "system", "content": self.system}] + self.history + [{"role": "user", "content": str(text)}]
        answer = self._complete(messages, image)
        self.history += [{"role": "user", "content": str(text)}, {"role": "assistant", "content": answer}]
        return answer

    def ask(self, text: str, image: Image = None, system: Optional[str] = None) -> str:
        """A single question without history."""
        return self._complete([{"role": "system", "content": system or self.system}, {"role": "user", "content": str(text)}], image)

    def ask_json(self, text: str, image: Image = None, system: Optional[str] = None) -> Any:
        """ask(), parsed as JSON (the first {...} or [...] in the answer)."""
        answer = self.ask(text + "\nAnswer with JSON only.", image, system)
        match = re.search(r"(\{.*\}|\[.*\])", answer, re.S)
        if not match:
            raise ValueError(f"no JSON in the answer: {answer[:200]}")
        return json.loads(match.group(1))

    def reset(self) -> None:
        self.history.clear()
