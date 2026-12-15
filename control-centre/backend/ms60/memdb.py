"""Tiny stand-in for sqlite3 when it is missing: keeps only what Store reads back."""
import json


class _Cur:
    def __init__(self, rows):
        self.rows = rows

    def fetchone(self):
        return self.rows[0] if self.rows else None

    def fetchall(self):
        return self.rows


class _Db:
    def __init__(self):
        self.kv, self.tel, self.routes = {}, [], {}

    def executescript(self, _):
        pass

    def commit(self):
        pass

    def execute(self, sql, args=()):
        s = sql.split()[0:3]
        if sql.startswith("REPLACE INTO kv"):
            self.kv[args[0]] = args[1]
        elif sql.startswith("SELECT j FROM kv"):
            return _Cur([(self.kv[args[0]],)] if args[0] in self.kv else [])
        elif sql.startswith("INSERT INTO telemetry"):
            self.tel.append(args)
            if len(self.tel) > 50000:
                del self.tel[:10000]
        elif sql.startswith("SELECT t, j FROM telemetry"):
            return _Cur([(t, j) for b, t, j in self.tel if b == args[0] and t >= args[1]])
        elif sql.startswith("REPLACE INTO routes"):
            self.routes[(args[0], args[1])] = (args[1], args[2], args[3])
        elif sql.startswith("SELECT version, t, j FROM routes"):
            return _Cur(sorted([v for (b, _), v in self.routes.items() if b == args[0]], key=lambda r: -r[0]))
        return _Cur([])


def connect(*a, **k):
    return _Db()
