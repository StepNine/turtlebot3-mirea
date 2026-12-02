import sys
import matplotlib.pyplot as plt
import pandas as pd

fig, ax = plt.subplots()
for name in sys.argv[1:]:
    d = pd.read_csv(name, header=None)
    t = d[0] + d[1] / 1e9
    ax.plot(t - t[0], d[12], label=name)
ax.set(xlabel='время, с', ylabel='скорость, м/с', title='Разгон TurtleBot3')
ax.grid()
ax.legend()
fig.savefig('speed.png')
