"""Train a random-forest item classifier on the auto-labelled blob features."""
import csv
import os

import joblib
import numpy as np
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import classification_report, confusion_matrix
from sklearn.model_selection import train_test_split

from ur5e_pick_perception import vision

BASE = os.path.expanduser('~/ur5e_ws/src/ur5e_pick_perception')


def main():
    with open(os.path.join(BASE, 'dataset', 'features.csv')) as f:
        rows = list(csv.reader(f))[1:]
    y = np.array([r[0] for r in rows])
    X = np.array([[float(v) for v in r[1:]] for r in rows], dtype=np.float32)
    print(f'{len(y)} samples; per class: ' +
          ', '.join(f'{c}={int((y == c).sum())}' for c in sorted(set(y))))

    X_tr, X_te, y_tr, y_te = train_test_split(X, y, test_size=0.25, random_state=0, stratify=y)
    clf = RandomForestClassifier(n_estimators=200, random_state=0).fit(X_tr, y_tr)
    pred = clf.predict(X_te)
    report = classification_report(y_te, pred, digits=3)
    cm = confusion_matrix(y_te, pred, labels=clf.classes_)
    importances = sorted(zip(vision.FEATURE_NAMES, clf.feature_importances_), key=lambda p: -p[1])

    text = (f'Classes: {list(clf.classes_)}\n\n{report}\nConfusion matrix (rows=true, cols=pred):\n{cm}\n\n'
            'Feature importances:\n' + '\n'.join(f'  {n:10s} {v:.3f}' for n, v in importances))
    print(text)

    os.makedirs(os.path.join(BASE, 'models'), exist_ok=True)
    clf_final = RandomForestClassifier(n_estimators=200, random_state=0).fit(X, y)  # use all data
    joblib.dump({'model': clf_final, 'features': vision.FEATURE_NAMES},
                os.path.join(BASE, 'models', 'item_classifier.joblib'))
    with open(os.path.join(BASE, 'models', 'training_report.txt'), 'w') as f:
        f.write(text)
    print('\nSaved models/item_classifier.joblib and models/training_report.txt')
