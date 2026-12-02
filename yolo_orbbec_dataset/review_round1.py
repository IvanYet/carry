import json
fs = json.load(open('review/index.json')); d = json.load(open('labels_draft.json'))
bad = [5,19,21,22,23,24,25,26,27,29,30,31,34,35,40,45,47,48,57,58,59,60,61,62,63,67,71,72,77,79,80,81,82,83,84,85,86,87,88,90,91,93,107,108,109,112,114,125,127,128,129,130,131,132,133,134,136,143,144,146,147,148,152,154,155,156,157,158,163,168,169,181,193,194,198,199,200,204,205,214,215,222,232,233,234,235,242,243,244,245,275,277,278,279,280,281,282,283,284,285,286,287,290,291,292,293,294,295,296,297,298,306,307,308,309,310,311,312,320,321,322,323,324,326,327,328,337,339,340,345,346,348]
discard = [206, 213, 262, 267]
empty = [207,208,209,210,211,212,263,264,265,266]
st = {}
for i, f in enumerate(fs):
    if i in discard: st[f] = 'discard'
    elif i in empty: st[f] = 'ok'; d[f] = []
    elif i in bad: st[f] = 'todo'
    else: st[f] = 'ok'
json.dump(d, open('labels_draft.json', 'w'), indent=0); json.dump(st, open('status.json', 'w'), indent=0)
from collections import Counter; print(Counter(st.values()))
