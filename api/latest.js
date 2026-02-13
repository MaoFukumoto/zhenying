const STORE_KEY = "__latestHealth";

function getLatestHealth() {
  return globalThis[STORE_KEY] ?? null;
}

export default function handler(req, res) {
  if (req.method !== "GET") {
    res.setHeader("Allow", "GET");
    return res.status(405).json({ ok: false });
  }

  return res.status(200).json(getLatestHealth());
}

