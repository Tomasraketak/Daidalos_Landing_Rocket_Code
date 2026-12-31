"""Obrys ramene pouzdra v5 pro sim.py: tenčí (3,9 mm) a širší (14,6 mm), zub má šířku jen v rozích (počítá sim.py)."""
import json,v4
def zapis():
    g=v4.prof(t=3.9,w=14.6);g['p']=[q for a in g['p'] for q in(([203.44,72.95],[201.14,75.4]) if abs(a[0]-203.64)<.01 else [a])];json.dump(g,open('v4.json','w'))
