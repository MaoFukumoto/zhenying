const STORE_KEY = "__latestHealth";

function setLatestHealth(data) {
  globalThis[STORE_KEY] = data;
}

export default function handler(req, res) {
  if (req.method !== "POST") {
    res.setHeader("Allow", "POST");
    return res.status(405).json({ ok: false });
  }

  const data = req.body;
  if (data === undefined) {
    return res.status(400).json({ ok: false });
  }

  // In-memory only (PoC). This resets on cold start.
  setLatestHealth(data);

  return res.status(200).json({ ok: true });
}
