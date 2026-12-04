"""prints the bend memory's recorded lane miles (for commasync -> comma home screen card)"""
import sqlite3
c = sqlite3.connect("/data/out/bendmem.sqlite")
print(round(int(c.execute("select value from meta where key='cells'").fetchone()[0]) * 5.0 / 1609.34))
