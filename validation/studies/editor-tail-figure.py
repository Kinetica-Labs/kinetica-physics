"""График нижней огибающей каждого номера кадра, без сглаживания или удаления выбросов."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

from editor_tails import SCENES

NAMES={"base":"Kinetica до", "after":"Kinetica после", "box":"Box3D"}
COLORS={"base":"#8c5a28", "after":"#007b5d", "box":"#255a9c"}

def main(source, output):
    with source.open() as f:
        rows=list(csv.DictReader(f))
    modes=[name for name in ("base","after","box") if any(r["engine"]==name for r in rows)]
    fig,axes=plt.subplots(7,2,figsize=(12,12),gridspec_kw={"width_ratios":[1.65,1]},sharex="col")
    for i,scene in enumerate(SCENES):
        for mode in modes:
            rs=sorted((r for r in rows if r["scene"]==scene and r["engine"]==mode),key=lambda r:int(r["frame"]))
            if len(rs)!=600: raise ValueError(scene)
            values=[float(r["min_ms"]) for r in rs]
            for col,end in enumerate((600,80)):
                ax=axes[i,col];ax.plot(range(end),values[:end],color=COLORS[mode],lw=0.9,alpha=0.88)
                ax.grid(axis="y",color="#dfe3e3",lw=0.65);ax.spines[["top","right"]].set_visible(False)
                ax.set_ylim(bottom=0)
        axes[i,0].set_ylabel(scene+"\nмс",rotation=0,ha="right",va="center",labelpad=8)
        ymax=max(ax.get_ylim()[1] for ax in axes[i]);[ax.set_ylim(0,ymax) for ax in axes[i]]
    axes[0,0].set_title("Вся запись, 600 кадров",loc="left");axes[0,1].set_title("Первые 80 кадров",loc="left")
    for ax in axes[-1]: ax.set_xlabel("Кадр, начиная с нуля")
    fig.suptitle("Минимальное время одного и того же кадра",x=0.115,ha="left",fontsize=17)
    fig.legend([Line2D([0],[0],color=COLORS[m],lw=2) for m in modes],[NAMES[m] for m in modes],loc="upper right",
               bbox_to_anchor=(0.98,0.985),frameon=False,ncol=len(modes))
    fig.subplots_adjust(left=.13,right=.985,top=.93,bottom=.055,hspace=.35,wspace=.12)
    with plt.rc_context({"svg.fonttype":"none"}):
        fig.savefig(output,metadata={"Date":None})
    plt.close(fig)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("frames",type=Path);parser.add_argument("output",type=Path)
    args=parser.parse_args();main(args.frames,args.output)
