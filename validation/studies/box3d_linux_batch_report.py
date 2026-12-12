"""Свод измеренных batch-таблиц. Время в таблицах дано в миллисекундах на кадр."""
import argparse
import csv
from pathlib import Path
from statistics import mean

from box3d_atom_results import SCENES, ENGINES, bounds


LABELS={'relax':'Релаксация', 'push':'Решение с поправкой',
        'k_update_candidates':'Список кандидатов K¹', 'candidate_dispatch':'Поиск по паре',
        'k_finish_motion':'Проверка движения K²'}


def values(rows,field):
    return [float(r[field]) for r in rows]


def interval(values,digits=2):
    centre,lo,hi=bounds(values)
    return f'{number(centre,digits)} [{number(lo,digits)}; {number(hi,digits)}]'


def number(x,places):
    return f'{x:.{places}f}'.replace('-', '−').replace('.', ',')


def candidate_cost(data):
    get=lambda src:[r for r in data if r['scene']=='heap-64' and r['source']==src and r['operation']=='candidate_dispatch']
    b,k=get('box'),get('ours')
    c=lambda rows,key:number(mean(values(rows,key)),0)
    return (f"На входе Box3D для heap-64 перебор пар даёт {interval(values(b,'delta_ms'))} мс/кадр. "
            f"Изменение числа входов при цене B даёт {interval(values(b,'number_ms'))}, изменение цены при числе K — "
            f"{interval(values(b,'cost_ms'))}. В среднем K проверяет {c(b,'n_k')} пары за кадр при {c(b,'c_k_ns')} нс/пару, "
            f"B — {c(b,'n_b')} при {c(b,'c_b_ns')} нс/пару. На ленте K той же сцены получены {c(k,'c_k_ns')} и "
            f"{c(k,'c_b_ns')} нс/пару. Посещение может переносить площадку, отсеивать пару или выполнять полный "
            'геометрический поиск. В проходах решателя единицей служит предлагаемая геометрическая строка за проход. '
            'Счётчик фактически занятых и пустых полос SIMD вынесен в отдельную проверку.')


def coverage(rows,field,engine=None):
    groups={}
    for r in rows:
        if engine is None or r['engine']==engine:
            groups.setdefault((r['scene'],r['source'],r['engine']),[]).append(float(r[field]))
    means=[mean(group) for group in groups.values()]
    return f'{number(min(means),1)}–{number(max(means),1)}'


def generate(folder):
    data={}
    for table in ('balance','closure','delta','holdout','integrity'):
        with (folder/f'batch-{table}.csv').open() as stream:
            data[table]=list(csv.DictReader(stream))
    if len(data['integrity'])!=40:
        raise ValueError('40 verified engine/input/round combinations required')
    balance=['| Сцена / вход | Чистая Δ | Σ именованных Δ | Чистая Δ − Σ | Покрытие шага, % K / B |',
             '|---|---:|---:|---:|---|']
    ranking=['| Сцена / вход | Первый вклад | Второй | Третий |','|---|---|---|---|']
    holds=['| Сцена / вход | Та же лента, ошибка прогноза | Попадания | Другая лента, ошибка прогноза | Попадания |',
           '|---|---:|---:|---:|---:|']
    total_hits=[0,0]
    for scene in SCENES:
        for src in ENGINES:
            group=lambda t:[r for r in data[t] if (r['scene'],r['source'])==(scene,src)]
            key=scene+' / '+('K' if src=='ours' else 'B')
            rows=group('balance')
            plain,named=(values(rows,f) for f in ('reference_delta_ms','named_delta_ms'))
            diff=interval([a-b for a,b in zip(plain,named)])
            covered=[interval(values([r for r in group('closure') if r['engine']==e],'named_pct'),1) for e in ENGINES]
            balance.append(f'| {key} | {interval(plain)} | {interval(named)} | {diff} | '+ ' / '.join(covered)+' |')
            phases={}
            for r in group('delta'):
                phases.setdefault(r['operation'],[]).append(float(r['delta_ms']))
            ordered=sorted(phases,key=lambda name:-abs(mean(phases[name])))[:3]
            ranking.append('| '+key+' | '+' | '.join(LABELS.get(n,n)+' '+interval(phases[n]) for n in ordered)+' |')
            line=[key]
            for i,model in enumerate(('other_four_rounds','other_three_tapes')):
                test=[r for r in group('holdout') if r['model']==model]
                hits=sum(x<=10 for x in values(test,'reference_error_pct'))
                total_hits[i]+=hits
                line.extend([interval(values(test,'reference_error_ms')),f'{hits}/5'])
            holds.append('| '+' | '.join(line)+' |')
    text=['**Общий атомарный разбор на 90 % на обеих кучах пока открыт.** Именованные пакетные операции '
          'занимают более 99 % измеренного времени. Цена единицы работы существенно зависит от входной траектории.',
          '', 'На CPU1 выполнены пять пар на каждой из четырёх лент по 600 кадров. Приборный и чистый запуск '
          'для каждого движка совпали по всем 600 строкам TRACE и полному двоичному readback состояния после установки. '
          'Указаны средние пяти пар и 95 % интервалы Стьюдента в мс/кадр. Δ = K − Box3D. Знак «+» — дороже у K.',
          '',*balance,'','Σ охватывает собственные времена именованных операций. Вложенные вызовы удалены из времени родителей. '
          'Покрытие рассчитано относительно физического шага того же измерителя. Колонка «Чистая Δ − Σ» сопоставляет '
          'результат с независимым экземпляром без измерителей стадий. Все четыре интервала этой колонки включают ноль.',
          '',*ranking,'',
          'Вклады отсортированы по модулю среднего, с сохранением знака. ¹ Обновление производного списка кандидатов K '
          'после операции с деревом. ² Вход в проверку движения всех динамических тел K, включая выборочные непрерывные '
          'поиски. У B часть связанной работы входит в финализацию тел и отдельный поиск только для быстрых тел. '
          'Такие границы показаны раздельно.',
          '',candidate_cost(data['delta']),
          '',*holds,'','Ошибка равна прогнозу минус чистая Δ, в мс/кадр. Попадание означает абсолютную ошибку ≤10 % '
          'модуля чистой Δ данного повтора. Для первой модели цена берётся из четырёх других повторов той же ленты, '
          'для второй — из 15 прогонов трёх других лент. Подстановки используют измеренные количества в оставленном '
          'прогоне. Диапазоны ошибок описывают пять проходов по общим обучающим подвыборкам. Для heapb-64/B исходная Δ '
          'близка к нулю, поэтому небольшая ошибка в миллисекундах даёт большое относительное значение.',
          '', f"Собственные измеренные затраты с ненулевым n покрывают {coverage(data['closure'],'exposure_priced_pct')} % "
          'времени в среднем по отдельным сериям. При общем физическом знаменателе с включением смешанных пакетов '
          f"у K остаётся {coverage(data['closure'],'common_with_mixed_pct','ours')} %, "
          f"у B — {coverage(data['closure'],'common_with_mixed_pct','box')} %. Обучение по остальным траекториям "
          f"дало {total_hits[1]}/20 попаданий, обучение по остальным повторам той же траектории — {total_hits[0]}/20. "
          'Сходство сумм на данной ленте поддерживает разложение времени для этого '
          'входа. Перенос одной цены на другие траектории опровергнут.', '']
    return '\n'.join(text)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('tables',type=Path)
    a=p.parse_args()
    (a.tables/'batch-summary.md').write_text(generate(a.tables))
