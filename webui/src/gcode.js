// A line of G-code in pieces, each with its kind: comments, O-words (label + keyword),
// parameters, operators/functions, punctuation, and G/M/T/F/S/N/axis words.
// Kinds: text, comment, g, m, tool, feed, lineno, axis, param, op, sub, punc.
const KIND = { G: 'g', M: 'm', T: 'tool', F: 'feed', S: 'feed', N: 'lineno' };
const OP = /^(?:EQ|NE|[GL][TE]|AND|X?OR|MOD|EXISTS|ABS|SQRT|ROUND|F(?:IX|UP)|EXP|LN|A?(?:SIN|COS|TAN))$/i;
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
      end = i + 1;
      kind = 'punc';
    } else if (alpha(c)) {
      end = i + 1;
      if ((c === 'o' || c === 'O') && (t[end] === '<' || digit(t[end] || ''))) {
        const named = t[end] === '<';
        if (named) {
          const close = t.indexOf('>', end);
          end = close < 0 ? t.length : close + 1;
        } else {
          while (end < t.length && digit(t[end])) end++;
        }
        put(plain, i, 'text');
        put(i, end, named ? 'sub' : 'lineno');
        let kw = end;
        while (t[kw] === ' ' || t[kw] === '\t') kw++;
        let kwEnd = kw;
        while (kwEnd < t.length && alpha(t[kwEnd])) kwEnd++;
        if (kwEnd > kw) {
          put(end, kw, 'text');
          put(kw, kwEnd, 'm');
          i = plain = kwEnd;
        } else {
          i = plain = end;
        }
        continue;
      } else if (end < t.length && alpha(t[end])) {
        while (end < t.length && alpha(t[end])) end++;
        if (OP.test(t.slice(i, end))) kind = 'op';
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
