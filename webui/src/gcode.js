// A line of G-code in pieces, each with its kind, as cli.py colours them: comments, O-words,
// parameters, and words with a value; inside [expressions] letters are operators and
// functions. Kinds: text, comment, g, m, tool, feed, lineno, axis, param.
const KIND = { G: 'g', M: 'm', T: 'tool', F: 'feed', S: 'feed', N: 'lineno' };
const digit = c => c >= '0' && c <= '9';
const alpha = c => /[A-Za-z]/.test(c);

export function pieces(t) {
  const out = [];
  let i = 0, plain = 0, depth = 0;
  const put = (from, to, kind) => {
    if (to > from) out.push([t.slice(from, to), kind]);
  };
  while (i < t.length) {
    const c = t[i];
    let end = i, kind = null;
    if (c === '(') {
      end = t.indexOf(')', i);
      end = end < 0 ? t.length : end + 1;
      kind = 'comment';
    } else if (c === ';') {
      end = t.length;
      kind = 'comment';
    } else if (c === '#') {
      end = i + 1;
      if (t[end] === '<') {
        const close = t.indexOf('>', end);
        end = close < 0 ? t.length : close + 1;
      } else {
        while (end < t.length && digit(t[end])) end++;
      }
      kind = 'param';
    } else if (c === '[' || c === ']') {
      depth = Math.max(0, depth + (c === '[' ? 1 : -1));
      i++;
      continue;
    } else if (alpha(c)) {
      end = i + 1;
      if ((c === 'o' || c === 'O') && (t[end] === '<' || digit(t[end] || ''))) {
        if (t[end] === '<') {
          const close = t.indexOf('>', end);
          end = close < 0 ? t.length : close + 1;
        } else {
          while (end < t.length && digit(t[end])) end++;
        }
        while (t[end] === ' ') end++;
        while (end < t.length && alpha(t[end])) end++;
        kind = 'm';
      } else {
        let v = end;
        while (t[v] === ' ') v++;
        let n = v;
        if (t[n] === '-' || t[n] === '+') n++;
        const digits = n;
        while (n < t.length && (digit(t[n]) || t[n] === '.')) n++;
        const number = n > digits;
        const valued = number || t[v] === '[' || t[v] === '#';
        if (number) end = n;
        if (valued && !depth) kind = KIND[c.toUpperCase()] || 'axis';
      }
    } else {
      i++;
      continue;
    }
    if (!kind) {
      i = end;
      continue;
    }
    put(plain, i, 'text');
    put(i, end, kind);
    i = plain = end;
  }
  put(plain, t.length, 'text');
  return out;
}
